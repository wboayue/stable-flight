//! Asks the flight controller for its diagnostics through the bridge's HTTP server
//! (`stable-flight-bridge`, `/diagnostics/*`): its health, its crash report, or a reboot.
//!
//! - `health`: the health report as markdown tables (uptime and versions, the estimate's
//!   health, arm blockers, each sensor, each task, each bus, the link's counters), then a
//!   verdict: healthy, or the sensors the vehicle is built with (`enabled`) that aren't healthy.
//!   Arm blockers and the estimate's health are shown, not judged: a vehicle still aligning
//!   reports them while healthy.
//! - `crash`: why the flight controller last reset, and where it panicked; none from a simulator.
//! - `reboot`, `dfu`: restart the flight controller, into its bootloader for `dfu`. Refused while
//!   armed; unsupported in SITL.
//!
//! `--json` prints one JSON object instead: `health` as `{"healthy", "unhealthy", "report"}`
//! (`report` the bridge's `HealthReport`, arm blockers by name), `crash` as `{"crash"}` (`null`
//! for none), `reboot` and `dfu` as `{"reboot", "accepted"}`, and a failed request as
//! `{"error", "http_status"}` (`http_status` `null` when the bridge didn't answer).
//!
//! | Status | Meaning |
//! |---|---|
//! | 0 | answered: healthy, a crash report (or none), a reboot accepted |
//! | 1 | answered no: unhealthy, or a reboot refused or unsupported |
//! | 2 | usage error |
//! | 3 | no answer: the bridge unreachable, no flight controller on the link (HTTP 503), another request in flight or one of the same kind just timed out (409), the flight controller silent (504), or a response that doesn't parse |
//!
//! ```text
//! just bridge                      # in one terminal, with the flight controller on its link
//! cargo run --bin fc_diag -- health
//! cargo run --bin fc_diag -- --json health
//! cargo run --bin fc_diag -- --bridge 192.168.1.30:14580 reboot
//! ```

use std::fmt::Write as _;
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::process;
use std::time::Duration;

use clap::{Parser, Subcommand};
use serde_json::{Value, json};
use stable_flight_link::diagnostics::{
    BusHealth, CrashReport, DiagnosticsReply, HealthReport, RebootReply, TaskHealth,
};
use stable_flight_link::stable_flight::estimation::{SensorKind, SensorStatus};
use thiserror::Error;

#[cfg(test)]
mod tests;

/// Ask the flight controller for its diagnostics through the bridge.
#[derive(Parser)]
struct Args {
    /// The bridge's HTTP server (its `--http-bind`).
    #[arg(long, default_value = "127.0.0.1:14580")]
    bridge: String,
    /// How long to wait for the bridge's answer, in s: longer than the bridge's own wait for
    /// the flight controller (3 s).
    #[arg(long = "timeout-s", value_name = "S", default_value = "5", value_parser = parse_timeout)]
    timeout: Duration,
    /// Print one JSON object rather than tables.
    #[arg(long)]
    json: bool,
    #[command(subcommand)]
    command: Request,
}

/// What to ask.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Subcommand)]
enum Request {
    /// The health report; exits 1 when a sensor the vehicle is built with isn't healthy.
    Health,
    /// Why the flight controller last reset.
    Crash,
    /// Restart the flight controller; exits 1 unless it accepts.
    Reboot,
    /// Restart the flight controller into its bootloader, to flash it; exits 1 unless it
    /// accepts.
    Dfu,
}

impl Request {
    /// The bridge route's method and path.
    fn route(self) -> (&'static str, &'static str) {
        match self {
            Request::Health => ("GET", "/diagnostics/health"),
            Request::Crash => ("GET", "/diagnostics/crash"),
            Request::Reboot => ("POST", "/diagnostics/reboot"),
            Request::Dfu => ("POST", "/diagnostics/dfu"),
        }
    }
}

/// Parses `--timeout-s`: seconds, positive and finite.
fn parse_timeout(s: &str) -> Result<Duration, String> {
    let seconds: f64 = s
        .trim()
        .parse()
        .map_err(|e| format!("{s:?} is not a number: {e}"))?;
    match Duration::try_from_secs_f64(seconds) {
        Ok(timeout) if !timeout.is_zero() => Ok(timeout),
        _ => Err(format!("must be positive and finite seconds, got {s}")),
    }
}

/// Exit status: answered yes.
const ANSWERED: i32 = 0;
/// Exit status: answered no (unhealthy, refused, unsupported).
const ANSWERED_NO: i32 = 1;
/// Exit status: no answer.
const NO_ANSWER: i32 = 3;

fn main() {
    let args = Args::parse();
    let (text, status) = match ask(&args.bridge, args.command, args.timeout) {
        Ok(reply) => answer(&reply, args.json),
        Err(error) => failure(&error, args.json),
    };
    println!("{text}");
    process::exit(status);
}

/// Why a request got no answer.
#[derive(Debug, Error)]
enum AskError {
    /// The bridge couldn't be reached, or broke off.
    #[error("bridge at {addr}: {source}")]
    Io {
        addr: String,
        source: std::io::Error,
    },
    /// The bridge answered with an HTTP error.
    #[error("HTTP {status}: {why}")]
    Http { status: u16, why: String },
    /// The bridge's response didn't parse.
    #[error("bad response from the bridge: {0}")]
    BadResponse(String),
}

impl AskError {
    fn http_status(&self) -> Option<u16> {
        match self {
            AskError::Http { status, .. } => Some(*status),
            _ => None,
        }
    }
}

/// Sends `request` to the bridge at `addr` and reads the flight controller's reply.
fn ask(addr: &str, request: Request, timeout: Duration) -> Result<DiagnosticsReply, AskError> {
    let (method, path) = request.route();
    let io = |source| AskError::Io {
        addr: addr.to_owned(),
        source,
    };
    let socket = addr
        .to_socket_addrs()
        .map_err(io)?
        .next()
        .ok_or_else(|| AskError::BadResponse(format!("{addr} resolves to no address")))?;
    let mut stream = TcpStream::connect_timeout(&socket, timeout).map_err(io)?;
    stream.set_read_timeout(Some(timeout)).map_err(io)?;
    stream.set_write_timeout(Some(timeout)).map_err(io)?;
    let head = format!(
        "{method} {path} HTTP/1.1\r\nHost: {addr}\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"
    );
    stream.write_all(head.as_bytes()).map_err(io)?;
    let mut response = String::new();
    stream.read_to_string(&mut response).map_err(io)?;
    parse_response(&response)
}

/// The reply in an HTTP response: a `200`'s body, or the error a non-`200` names.
fn parse_response(response: &str) -> Result<DiagnosticsReply, AskError> {
    let bad = |why: &str| AskError::BadResponse(why.to_owned());
    let (head, body) = response
        .split_once("\r\n\r\n")
        .ok_or_else(|| bad("no end to the head"))?;
    let status: u16 = head
        .lines()
        .next()
        .and_then(|line| line.split_whitespace().nth(1))
        .and_then(|code| code.parse().ok())
        .ok_or_else(|| bad("no status code"))?;
    if status != 200 {
        let why = serde_json::from_str::<Value>(body)
            .ok()
            .and_then(|json| json["error"].as_str().map(str::to_owned))
            .unwrap_or_else(|| "no reason given".to_owned());
        return Err(AskError::Http { status, why });
    }
    serde_json::from_str(body).map_err(|e| AskError::BadResponse(e.to_string()))
}

/// The text to print for `reply` and the exit status it means.
fn answer(reply: &DiagnosticsReply, as_json: bool) -> (String, i32) {
    match reply {
        DiagnosticsReply::Health(report) => {
            let unhealthy = unhealthy_sensors(report);
            let status = if unhealthy.is_empty() {
                ANSWERED
            } else {
                ANSWERED_NO
            };
            let text = if as_json {
                json!({
                    "healthy": unhealthy.is_empty(),
                    "unhealthy": unhealthy,
                    "report": report,
                })
                .to_string()
            } else {
                health_tables(report, &unhealthy)
            };
            (text, status)
        }
        DiagnosticsReply::CrashReport(crash) => {
            let text = if as_json {
                json!({ "crash": crash }).to_string()
            } else {
                crash_text(crash.as_ref())
            };
            (text, ANSWERED)
        }
        DiagnosticsReply::Reboot(reboot) => {
            let accepted = *reboot == RebootReply::Accepted;
            let text = if as_json {
                json!({ "reboot": reboot, "accepted": accepted }).to_string()
            } else {
                format!("reboot: {reboot:?}")
            };
            (text, if accepted { ANSWERED } else { ANSWERED_NO })
        }
    }
}

/// The text to print for a request that got no answer, and [`NO_ANSWER`].
fn failure(error: &AskError, as_json: bool) -> (String, i32) {
    let text = if as_json {
        json!({ "error": error.to_string(), "http_status": error.http_status() }).to_string()
    } else {
        format!("fc_diag: {error}")
    };
    (text, NO_ANSWER)
}

/// Each sensor's name (`imu`, `baro`, ..., as the report's JSON fields) and row, in
/// [`SensorKind::ALL`] order.
fn sensors(report: &HealthReport) -> impl Iterator<Item = (String, SensorStatus)> + '_ {
    SensorKind::ALL.into_iter().map(|kind| {
        let name = format!("{kind:?}").to_lowercase();
        (name, report.sensors.status(kind))
    })
}

/// The sensors the vehicle is built with that aren't healthy.
fn unhealthy_sensors(report: &HealthReport) -> Vec<String> {
    sensors(report)
        .filter(|(_, status)| status.enabled && !status.healthy)
        .map(|(name, _)| name)
        .collect()
}

/// The health report as markdown tables, then the verdict.
fn health_tables(report: &HealthReport, unhealthy: &[String]) -> String {
    let mut out = String::new();
    let yes = |flag: bool| if flag { "yes" } else { "no" };
    let _ = writeln!(
        out,
        "uptime {:.1} s, firmware {}, protocol {}",
        f64::from(report.uptime_ms) / 1000.0,
        report.firmware_version,
        report.protocol_version
    );
    let estimator = &report.estimator;
    let _ = writeln!(
        out,
        "estimate trusted: tilt {}, heading {}, vertical {}, horizontal {}",
        yes(estimator.tilt),
        yes(estimator.heading),
        yes(estimator.vertical),
        yes(estimator.horizontal)
    );
    let blockers: Vec<_> = report
        .arm_blockers
        .iter()
        .map(|blocker| format!("{blocker:?}"))
        .collect();
    let blockers = if blockers.is_empty() {
        "none".to_owned()
    } else {
        blockers.join(", ")
    };
    let _ = writeln!(out, "arm blockers: {blockers}\n");

    let _ = writeln!(
        out,
        "| Sensor | Present | Enabled | Healthy | Samples | Unusable | Since last (ms) | Rate (Hz) |"
    );
    let _ = writeln!(out, "|---|---|---|---|---:|---:|---:|---:|");
    for (name, status) in sensors(report) {
        let since_last = status
            .since_last_ms
            .map_or_else(|| "—".to_owned(), |ms| ms.to_string());
        let _ = writeln!(
            out,
            "| {name} | {} | {} | {} | {} | {} | {since_last} | {} |",
            yes(status.present),
            yes(status.enabled),
            yes(status.healthy),
            status.samples,
            status.unusable,
            status.rate_hz
        );
    }

    if !report.tasks.is_empty() {
        let _ = writeln!(
            out,
            "\n| Task | Runs | Target (Hz) | Rate (Hz) | Max run (µs) | Overruns | Slips |"
        );
        let _ = writeln!(out, "|---|---:|---:|---:|---:|---:|---:|");
        for task in &report.tasks {
            let TaskHealth {
                task,
                runs,
                target_rate_hz,
                rate_hz,
                max_run_us,
                overruns,
                slips,
            } = task;
            let _ = writeln!(
                out,
                "| {task:?} | {runs} | {target_rate_hz} | {rate_hz:.2} | {max_run_us} | {overruns} | {slips} |"
            );
        }
    }

    if !report.buses.is_empty() {
        let _ = writeln!(out, "\n| Bus | Transactions | Errors |");
        let _ = writeln!(out, "|---|---:|---:|");
        for BusHealth {
            bus,
            transactions,
            errors,
        } in &report.buses
        {
            let _ = writeln!(out, "| {bus:?} | {transactions} | {errors} |");
        }
    }

    let link = &report.link;
    let _ = writeln!(
        out,
        "\nlink: {} frames in ({} undecoded, {} dropped), {} out ({} send errors)\n",
        link.frames_in, link.decode_errors, link.dropped_in, link.frames_out, link.send_errors
    );
    if unhealthy.is_empty() {
        out.push_str("healthy");
    } else {
        let _ = write!(out, "UNHEALTHY: {}", unhealthy.join(", "));
    }
    out
}

/// The crash report as a sentence.
fn crash_text(crash: Option<&CrashReport>) -> String {
    let Some(crash) = crash else {
        return "crash report: none kept".to_owned();
    };
    match &crash.panic {
        Some(panic) => format!(
            "reset: {:?}, after a panic at {}:{}:{}",
            crash.reset_cause, panic.file, panic.line, panic.column
        ),
        None => format!("reset: {:?}, no panic", crash.reset_cause),
    }
}
