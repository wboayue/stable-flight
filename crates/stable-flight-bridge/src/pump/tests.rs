use std::io;

use assert2::check;
use mavlink::Message;
use mavlink::error::ParserError;
use stable_flight_link::loopback::{FailingLink, Loopback, LoopbackLink, LoopbackRx, LoopbackTx};
use stable_flight_link::{Control, ParamRequest, Uplink};
use stable_flight_mavlink::testing::MockConnection;

use super::*;
use crate::bridge::BridgeConfig;
use crate::test_support::{GCS, heartbeat, param, request_list};

const DEPTH: usize = 128;

type LoopbackPump<'a> = Pump<LoopbackRx<'a, DEPTH>, LoopbackTx<'a, DEPTH>>;

/// A pump on one end of `loopback`, with the flight controller's end and the ground station
/// returned for the test to drive.
fn pump(
    loopback: &Loopback<DEPTH>,
    gcs: MockConnection,
) -> (LoopbackPump<'_>, LoopbackLink<'_, DEPTH>) {
    let (bridge_end, fc) = loopback.split();
    let (rx, tx) = bridge_end.into_halves();
    let pump = Pump::new(rx, tx, Box::new(gcs), Bridge::new(BridgeConfig::default()));
    (pump, fc)
}

fn send(fc: &mut LoopbackLink<'_, DEPTH>, msg: &Downlink) {
    fc.send_message(msg, &mut [0u8; MAX_FRAME_LEN])
        .expect("loopback has room");
}

fn uplinks(fc: &mut LoopbackLink<'_, DEPTH>) -> Vec<Uplink> {
    let mut buf = [0u8; MAX_FRAME_LEN];
    std::iter::from_fn(|| fc.recv_message::<Uplink>(&mut buf).expect("valid uplink")).collect()
}

#[test]
fn moves_messages_both_ways_as_the_flight_controller() {
    let loopback = Loopback::new();
    let gcs = MockConnection::default();
    let (mut pump, mut fc) = pump(&loopback, gcs.clone());

    send(&mut fc, &heartbeat(false));
    send(&mut fc, &Downlink::Param(param("A", 1.0, 0, 1)));
    let activity = pump.step(Instant::now());

    check!(activity.downlinks == 2);
    let sent = gcs.sent();
    let config = BridgeConfig::default();
    check!(
        sent.iter()
            .all(|(h, _)| (h.system_id, h.component_id) == (config.system_id, config.component_id)),
        "sent as the flight controller"
    );
    let names: Vec<_> = sent.iter().map(|(_, msg)| msg.message_name()).collect();
    check!(names == ["PARAM_VALUE", "HEARTBEAT"]);
    check!(
        uplinks(&mut fc) == [Uplink::Param(ParamRequest::List)],
        "listing on appearing"
    );

    gcs.push_received(GCS, request_list());
    let activity = pump.step(Instant::now());

    check!(activity.mavlink == 1);
    check!(
        uplinks(&mut fc)
            == [
                Uplink::Param(ParamRequest::List),
                // The ground station is alive now, so the link heartbeat starts.
                Uplink::Control(Control::Heartbeat),
            ]
    );
}

#[test]
fn forwards_flight_controller_state_as_mavlink() {
    let loopback = Loopback::new();
    let gcs = MockConnection::default();
    let (mut pump, mut fc) = pump(&loopback, gcs.clone());

    send(&mut fc, &heartbeat(false));
    send(
        &mut fc,
        &Downlink::State(stable_flight_link::stable_flight::VehicleState {
            roll_rad: 10_f32.to_radians(),
            ..Default::default()
        }),
    );
    pump.step(Instant::now());

    let attitude = gcs.sent().into_iter().find_map(|(_, msg)| match msg {
        MavMessage::ATTITUDE(data) => Some(data),
        _ => None,
    });
    check!(attitude.map(|a| a.roll) == Some(10_f32.to_radians()));
}

/// How a row sets up the pass.
enum Setup {
    /// Raw bytes on the link, then a heartbeat.
    GarbageFrameThenHeartbeat,
    /// The ground station's `try_recv` fails with this, then a param listing request arrives.
    GcsErrorThenRequest(fn() -> MessageReadError),
    /// The flight controller appears, so the pump sends a heartbeat; every send fails.
    FailingSends,
}

#[test]
fn applies_the_error_policy_per_side() {
    // (case, setup, expected activity, ground-station results left unread)
    let cases = [
        (
            "link frame that doesn't decode is skipped; the next is read",
            Setup::GarbageFrameThenHeartbeat,
            Activity {
                downlinks: 1,
                dropped: 1,
                ..Activity::default()
            },
            0,
        ),
        (
            "MAVLink that doesn't parse is skipped; the next is read",
            Setup::GcsErrorThenRequest(|| {
                MessageReadError::Parse(ParserError::UnknownMessage { id: 9999 })
            }),
            Activity {
                mavlink: 1,
                dropped: 1,
                ..Activity::default()
            },
            0,
        ),
        (
            "ground-station receive error ends its reads for the pass",
            Setup::GcsErrorThenRequest(|| {
                MessageReadError::Io(io::Error::from(io::ErrorKind::ConnectionReset))
            }),
            Activity {
                failures: 1,
                ..Activity::default()
            },
            1,
        ),
        (
            "failed sends are dropped; the pass continues",
            Setup::FailingSends,
            Activity {
                downlinks: 1,
                failures: 1,
                ..Activity::default()
            },
            0,
        ),
    ];
    for (case, setup, expected, unread) in cases {
        let loopback = Loopback::new();
        let gcs = match setup {
            Setup::FailingSends => MockConnection::failing(),
            _ => MockConnection::default(),
        };
        let (mut pump, mut fc) = pump(&loopback, gcs.clone());
        match setup {
            Setup::GarbageFrameThenHeartbeat => {
                fc.send(&[1, 2, 3, 0]).expect("loopback has room");
                send(&mut fc, &heartbeat(false));
            }
            Setup::GcsErrorThenRequest(error) => {
                gcs.push_error(error());
                gcs.push_received(GCS, request_list());
            }
            Setup::FailingSends => send(&mut fc, &heartbeat(false)),
        }

        check!(pump.step(Instant::now()) == expected, "{case}");
        check!(gcs.pending() == unread, "{case}");
    }
}

#[test]
fn link_failure_still_serves_the_ground_station() {
    let gcs = MockConnection::default();
    let mut pump = Pump::new(
        FailingLink,
        FailingLink,
        Box::new(gcs.clone()),
        Bridge::new(BridgeConfig::default()),
    );
    gcs.push_received(GCS, request_list());

    let activity = pump.step(Instant::now());

    // The receive fails, the request is read, and forwarding the listing request fails.
    check!(
        activity
            == Activity {
                mavlink: 1,
                failures: 2,
                ..Activity::default()
            }
    );
}

#[test]
fn reads_at_most_a_bounded_batch_per_side_per_pass() {
    let loopback = Loopback::new();
    let gcs = MockConnection::default();
    let (mut pump, mut fc) = pump(&loopback, gcs.clone());
    let queued = MAX_READS_PER_PASS + 6;
    for _ in 0..queued {
        send(&mut fc, &heartbeat(false));
        gcs.push_received(GCS, request_list());
    }

    let first = pump.step(Instant::now());
    let second = pump.step(Instant::now());

    check!((first.downlinks, first.mavlink) == (MAX_READS_PER_PASS, MAX_READS_PER_PASS));
    check!((second.downlinks, second.mavlink) == (6, 6));
}

#[test]
fn forwards_the_ground_stations_joystick_as_commands() {
    let loopback = Loopback::new();
    let gcs = MockConnection::default();
    let (mut pump, mut fc) = pump(&loopback, gcs.clone());
    send(&mut fc, &heartbeat(false));
    pump.step(Instant::now());
    uplinks(&mut fc);

    gcs.push_received(
        GCS,
        MavMessage::MANUAL_CONTROL(mavlink::common::MANUAL_CONTROL_DATA {
            target: 1,
            x: 0,
            y: 500,
            z: 600,
            r: 0,
            ..Default::default()
        }),
    );
    pump.step(Instant::now());

    let commands: Vec<_> = uplinks(&mut fc)
        .into_iter()
        .filter_map(|u| match u {
            Uplink::Control(Control::Command(c)) => Some(c.input),
            _ => None,
        })
        .collect();
    // The default throttle is a climb rate: z 600 is a fifth of the way up from center.
    let [stable_flight_link::stable_flight::ControlInput::AltitudeHold(sticks)] = commands[..]
    else {
        panic!("expected one altitude hold, got {commands:?}");
    };
    check!(sticks.roll == 0.5);
    check!((sticks.climb - 0.2).abs() < 1e-6);
}

/// A buffered file the test keeps a handle to: writes wait in `pending` until a flush moves
/// them to `flushed`, what a stopped bridge leaves on disk.
#[derive(Clone, Default)]
struct SharedBuf(std::rc::Rc<std::cell::RefCell<Buffered>>);

#[derive(Default)]
struct Buffered {
    pending: Vec<u8>,
    flushed: Vec<u8>,
    flushes: usize,
}

impl io::Write for SharedBuf {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().pending.extend_from_slice(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        let mut file = self.0.borrow_mut();
        let pending = core::mem::take(&mut file.pending);
        file.flushed.extend_from_slice(&pending);
        file.flushes += 1;
        Ok(())
    }
}

/// With a flight log, each link message the pump receives is appended in order, after the
/// header, decoded or not by the bridge, and flushed by the end of the pass; a pass that
/// receives nothing doesn't flush.
#[test]
fn logs_every_link_message_it_receives() {
    use stable_flight_link::flight_log::{self, LogEntry, LogHeader};

    let loopback = Loopback::new();
    let (pump, mut fc) = pump(&loopback, MockConnection::default());
    let buf = SharedBuf::default();
    let header = LogHeader::new("test", 0);
    let out: Box<dyn io::Write> = Box::new(buf.clone());
    let mut pump = pump.with_log(LogWriter::new(out, &header).expect("header written"));

    let messages = [heartbeat(false), Downlink::Param(param("A", 1.0, 0, 1))];
    for message in &messages {
        send(&mut fc, message);
    }
    pump.step(Instant::now());

    let mut bytes = buf.0.borrow().flushed.clone();
    let entries: Vec<_> = flight_log::frames(&mut bytes).collect();
    let mut expected = vec![Ok(LogEntry::Header(header))];
    expected.extend(messages.into_iter().map(|m| Ok(LogEntry::Downlink(m))));
    check!(entries == expected);
    check!(buf.0.borrow().pending.is_empty());

    pump.step(Instant::now());
    check!(buf.0.borrow().flushes == 1, "an idle pass flushes nothing");
}

/// A diagnostics request from the HTTP side reaches the flight controller, and its reply
/// comes back to the asker; with no flight controller the asker hears so at once.
#[test]
fn carries_a_diagnostics_request_and_its_reply() {
    use std::sync::mpsc;

    use stable_flight_link::diagnostics::{DiagnosticsReply, DiagnosticsRequest, RebootReply};

    use crate::diagnostics::{DiagnosticsCall, DiagnosticsError};

    let loopback = Loopback::new();
    let (pump, mut fc) = pump(&loopback, MockConnection::default());
    let (calls_tx, calls) = mpsc::channel();
    let mut pump = pump.with_diagnostics(calls);
    let reboot = DiagnosticsRequest::Reboot {
        to_bootloader: false,
    };
    let call = |request| {
        let (answer, answered) = mpsc::sync_channel(1);
        calls_tx
            .send(DiagnosticsCall { request, answer })
            .expect("pump listens");
        answered
    };

    let answered = call(reboot);
    pump.step(Instant::now());
    check!(answered.try_recv() == Ok(Err(DiagnosticsError::NoFlightController)));

    send(&mut fc, &heartbeat(false));
    let answered = call(reboot);
    pump.step(Instant::now());
    check!(uplinks(&mut fc).contains(&Uplink::Diagnostics(reboot)));
    check!(answered.try_recv().is_err(), "waiting for the reply");

    let busy = call(DiagnosticsRequest::Health);
    pump.step(Instant::now());
    check!(busy.try_recv() == Ok(Err(DiagnosticsError::Busy)));

    let reply = DiagnosticsReply::Reboot(RebootReply::Unsupported);
    send(&mut fc, &Downlink::Diagnostics(reply.clone()));
    pump.step(Instant::now());
    check!(answered.try_recv() == Ok(Ok(reply)));
}

/// An answer with no asker (a pump without the HTTP side) is dropped.
#[test]
fn drops_a_diagnostics_answer_nobody_waits_for() {
    let loopback = Loopback::new();
    let (mut pump, _fc) = pump(&loopback, MockConnection::default());
    pump.out.diagnostics.push(Ok(
        stable_flight_link::diagnostics::DiagnosticsReply::CrashReport(None),
    ));
    pump.step(Instant::now());
    check!(pump.out.diagnostics.is_empty());
}
