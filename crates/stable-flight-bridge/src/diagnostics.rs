//! Diagnostics requests from the HTTP server, answered by the flight controller over the link:
//! [`DiagnosticsService`] tracks the one request in flight with no I/O; a [`DiagnosticsCall`]
//! carries a request from the server's thread to the [`Pump`](crate::pump::Pump) and its
//! answer back.

use std::sync::mpsc::{self, Receiver, Sender, SyncSender};
use std::time::{Duration, Instant};

use log::debug;
use stable_flight_link::Uplink;
use stable_flight_link::diagnostics::{DiagnosticsReply, DiagnosticsRequest};
use thiserror::Error;

use crate::outbox::Outbox;

#[cfg(test)]
mod tests;

/// Why a diagnostics request got no reply from the flight controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
pub(crate) enum DiagnosticsError {
    /// The flight controller hasn't been heard from within the bridge's timeout.
    #[error("no flight controller on the link")]
    NoFlightController,
    /// Another request is waiting for its reply.
    #[error("another diagnostics request is in flight")]
    Busy,
    /// The flight controller didn't reply in time.
    #[error("the flight controller didn't reply within {} ms", .0.as_millis())]
    Timeout(Duration),
    /// The pump stopped, or didn't take the request in time.
    #[error("the bridge didn't take the request")]
    BridgeStopped,
}

/// What a diagnostics request came to: the flight controller's reply, or why there is none.
pub(crate) type DiagnosticsAnswer = Result<DiagnosticsReply, DiagnosticsError>;

/// The request in flight.
#[derive(Debug, Clone, Copy)]
struct Pending {
    request: DiagnosticsRequest,
    sent_at: Instant,
}

/// Sends one diagnostics request to the flight controller at a time and matches its reply.
///
/// [`request`](Self::request) queues the uplink, or refuses with no flight controller or a
/// request already in flight. The reply of the same kind ([`answers`]) settles it, queued in
/// [`Outbox::diagnostics`]; with none within `timeout`, [`poll`](Self::poll) settles it
/// [`Timeout`](DiagnosticsError::Timeout). A reply with nothing waiting for it (late, or for
/// another companion) is ignored.
#[derive(Debug)]
pub(crate) struct DiagnosticsService {
    timeout: Duration,
    pending: Option<Pending>,
}

impl DiagnosticsService {
    /// A service giving up on a reply after `timeout`.
    pub(crate) fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            pending: None,
        }
    }

    /// Sends `request` at `now` when the flight controller is alive (`fc_alive`) and nothing
    /// else is in flight.
    pub(crate) fn request(
        &mut self,
        request: DiagnosticsRequest,
        fc_alive: bool,
        now: Instant,
        out: &mut Outbox,
    ) -> Result<(), DiagnosticsError> {
        if !fc_alive {
            return Err(DiagnosticsError::NoFlightController);
        }
        if self.pending.is_some() {
            return Err(DiagnosticsError::Busy);
        }
        self.pending = Some(Pending {
            request,
            sent_at: now,
        });
        out.to_fc.push(Uplink::Diagnostics(request));
        Ok(())
    }

    /// Settles the request in flight with `reply`, if it answers it.
    pub(crate) fn on_reply(&mut self, reply: &DiagnosticsReply, out: &mut Outbox) {
        match self.pending {
            Some(pending) if answers(reply, pending.request) => {
                self.pending = None;
                out.diagnostics.push(Ok(reply.clone()));
            }
            _ => debug!("diagnostics reply with no request waiting for it: ignored"),
        }
    }

    /// Settles the request in flight [`Timeout`](DiagnosticsError::Timeout) once `timeout` has
    /// passed at `now`.
    pub(crate) fn poll(&mut self, now: Instant, out: &mut Outbox) {
        if let Some(pending) = self.pending
            && now.saturating_duration_since(pending.sent_at) >= self.timeout
        {
            self.pending = None;
            out.diagnostics
                .push(Err(DiagnosticsError::Timeout(self.timeout)));
        }
    }
}

/// Whether `reply` is the kind `request` is answered with.
fn answers(reply: &DiagnosticsReply, request: DiagnosticsRequest) -> bool {
    matches!(
        (reply, request),
        (DiagnosticsReply::Health(_), DiagnosticsRequest::Health)
            | (
                DiagnosticsReply::CrashReport(_),
                DiagnosticsRequest::CrashReport
            )
            | (
                DiagnosticsReply::Reboot(_),
                DiagnosticsRequest::Reboot { .. }
            )
    )
}

/// A request from the HTTP server's thread, with where its answer goes.
#[derive(Debug)]
pub(crate) struct DiagnosticsCall {
    pub(crate) request: DiagnosticsRequest,
    pub(crate) answer: SyncSender<DiagnosticsAnswer>,
}

/// The HTTP server's end of the channel to the pump: [`ask`](Self::ask) sends a request and
/// waits for its answer.
#[derive(Debug, Clone)]
pub(crate) struct DiagnosticsClient {
    calls: Sender<DiagnosticsCall>,
    wait: Duration,
}

impl DiagnosticsClient {
    /// A client and the pump's end of its channel; [`ask`](Self::ask) waits at most `wait` for
    /// an answer, which should outlast the service's timeout so the pump's answer arrives first.
    pub(crate) fn new(wait: Duration) -> (Self, Receiver<DiagnosticsCall>) {
        let (calls, receiver) = mpsc::channel();
        (Self { calls, wait }, receiver)
    }

    /// Sends `request` to the pump and waits for its answer;
    /// [`BridgeStopped`](DiagnosticsError::BridgeStopped) when the pump is gone or doesn't
    /// answer within the wait.
    pub(crate) fn ask(&self, request: DiagnosticsRequest) -> DiagnosticsAnswer {
        let (answer, answered) = mpsc::sync_channel(1);
        self.calls
            .send(DiagnosticsCall { request, answer })
            .map_err(|_| DiagnosticsError::BridgeStopped)?;
        answered
            .recv_timeout(self.wait)
            .unwrap_or(Err(DiagnosticsError::BridgeStopped))
    }
}
