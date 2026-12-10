use std::thread;

use assert2::check;
use stable_flight_link::diagnostics::{HealthReport, RebootReply};

use super::*;

const TIMEOUT: Duration = Duration::from_secs(2);
const HEALTH: DiagnosticsRequest = DiagnosticsRequest::Health;

fn health_reply() -> DiagnosticsReply {
    DiagnosticsReply::Health(HealthReport::default())
}

#[test]
fn sends_a_request_only_to_a_live_flight_controller_one_at_a_time() {
    let now = Instant::now();
    let mut service = DiagnosticsService::new(TIMEOUT);
    let mut out = Outbox::default();

    check!(
        service.request(HEALTH, false, now, &mut out) == Err(DiagnosticsError::NoFlightController)
    );
    check!(out.to_fc.is_empty());

    check!(service.request(HEALTH, true, now, &mut out) == Ok(()));
    check!(out.to_fc == [Uplink::Diagnostics(HEALTH)]);

    let crash = DiagnosticsRequest::CrashReport;
    check!(service.request(crash, true, now, &mut out) == Err(DiagnosticsError::Busy));
    check!(out.to_fc.len() == 1);
}

#[test]
fn settles_a_request_with_the_reply_of_its_kind_only() {
    let reboot = DiagnosticsRequest::Reboot {
        to_bootloader: true,
    };
    let unsupported = DiagnosticsReply::Reboot(RebootReply::Unsupported);
    let crash = DiagnosticsReply::CrashReport(None);
    // (request, replies that don't answer it, the one that does)
    let cases = [
        (
            HEALTH,
            vec![crash.clone(), unsupported.clone()],
            health_reply(),
        ),
        (
            DiagnosticsRequest::CrashReport,
            vec![health_reply(), unsupported.clone()],
            crash.clone(),
        ),
        (
            reboot,
            vec![health_reply(), crash.clone()],
            unsupported.clone(),
        ),
    ];
    for (request, others, reply) in cases {
        let now = Instant::now();
        let mut service = DiagnosticsService::new(TIMEOUT);
        let mut out = Outbox::default();
        service.request(request, true, now, &mut out).expect("sent");
        for other in &others {
            service.on_reply(other, &mut out);
        }
        check!(
            out.diagnostics.is_empty(),
            "{request:?}: another kind is ignored"
        );

        service.on_reply(&reply, &mut out);
        check!(out.diagnostics == [Ok(reply.clone())], "{request:?}");
        // Settled: a repeat is ignored, and the next request goes out.
        service.on_reply(&reply, &mut out);
        check!(out.diagnostics.len() == 1, "{request:?}");
        check!(
            service.request(request, true, now, &mut out) == Ok(()),
            "{request:?}"
        );
    }
}

#[test]
fn ignores_a_reply_nothing_waits_for() {
    let mut service = DiagnosticsService::new(TIMEOUT);
    let mut out = Outbox::default();
    service.on_reply(&health_reply(), &mut out);
    check!(out.diagnostics.is_empty());
}

#[test]
fn times_out_a_request_unanswered_for_the_timeout() {
    let sent = Instant::now();
    let mut service = DiagnosticsService::new(TIMEOUT);
    let mut out = Outbox::default();
    service.poll(sent + TIMEOUT, &mut out);
    check!(out.diagnostics.is_empty(), "nothing in flight");

    service.request(HEALTH, true, sent, &mut out).expect("sent");
    service.poll(sent + TIMEOUT - Duration::from_millis(1), &mut out);
    check!(out.diagnostics.is_empty());
    service.poll(sent + TIMEOUT, &mut out);
    check!(out.diagnostics == [Err(DiagnosticsError::Timeout(TIMEOUT))]);

    // Settled: a late reply is ignored, and the next request goes out.
    service.on_reply(&health_reply(), &mut out);
    check!(out.diagnostics.len() == 1);
    check!(service.request(HEALTH, true, sent + TIMEOUT, &mut out) == Ok(()));
}

#[test]
fn a_client_gets_the_pumps_answer_or_learns_the_bridge_stopped() {
    // Answered.
    let (client, calls) = DiagnosticsClient::new(TIMEOUT);
    let pump = thread::spawn(move || {
        let call = calls.recv().expect("a call");
        check!(call.request == HEALTH);
        call.answer
            .send(Ok(health_reply()))
            .expect("the client waits");
    });
    check!(client.ask(HEALTH) == Ok(health_reply()));
    pump.join().expect("pump thread");

    // The pump is gone.
    let (client, calls) = DiagnosticsClient::new(TIMEOUT);
    drop(calls);
    check!(client.ask(HEALTH) == Err(DiagnosticsError::BridgeStopped));

    // The pump takes the call but never answers within the wait.
    let (client, _calls) = DiagnosticsClient::new(Duration::from_millis(10));
    check!(client.ask(HEALTH) == Err(DiagnosticsError::BridgeStopped));
}

#[test]
fn errors_say_why() {
    let cases = [
        (
            DiagnosticsError::NoFlightController,
            "no flight controller on the link",
        ),
        (
            DiagnosticsError::Busy,
            "another diagnostics request is in flight",
        ),
        (
            DiagnosticsError::Timeout(TIMEOUT),
            "the flight controller didn't reply within 2000 ms",
        ),
        (
            DiagnosticsError::BridgeStopped,
            "the bridge didn't take the request",
        ),
    ];
    for (error, text) in cases {
        check!(error.to_string() == text);
    }
}
