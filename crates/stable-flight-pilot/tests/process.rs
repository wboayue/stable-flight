//! The pilot binary as an agent runs it: started from the command line, judged by its JSON
//! events, `GET /status`, and exit status, and stopped by SIGTERM.

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream, UdpSocket};
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use assert2::{assert, check};
use stable_flight_link::flight_log::{self, LogEntry};
use stable_flight_link::stable_flight::{ControlMode, FlightModeReport};
use stable_flight_link::udp::UdpLink;
use stable_flight_link::{Downlink, MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink};
use stable_flight_pilot::run::{EXIT_FORCED, EXIT_START_FAILED, EXIT_STOPPED};

const PILOT: &str = env!("CARGO_BIN_EXE_stable-flight-pilot");
/// Longest wait for the pilot to do something it should do within milliseconds.
const WAIT: Duration = Duration::from_secs(10);

/// A localhost address no one listens on now (a port the OS just handed out and took back).
fn free_udp() -> String {
    let socket = UdpSocket::bind("127.0.0.1:0").expect("binds");
    socket.local_addr().expect("bound").to_string()
}

fn free_tcp() -> String {
    let listener = TcpListener::bind("127.0.0.1:0").expect("binds");
    listener.local_addr().expect("bound").to_string()
}

fn heartbeat() -> Downlink {
    Downlink::Heartbeat {
        armed: false,
        mode: ControlMode::Attitude,
        flight_mode: FlightModeReport::default(),
        link_ok: false,
        landed: None,
        home: Default::default(),
    }
}

/// Sends SIGTERM to `child`, as `kill` does.
fn terminate(child: &Child) {
    signal(child, "TERM");
}

/// Sends `child` the signal named `name` (`TERM`, `INT`, `STOP`, `CONT`).
fn signal(child: &Child, name: &str) {
    let status = Command::new("kill")
        .args([&format!("-{name}"), &child.id().to_string()])
        .status()
        .expect("kill runs");
    assert!(status.success());
}

/// The body of `GET <path>` from the server at `addr`.
fn get(addr: &str, path: &str) -> String {
    let mut stream = TcpStream::connect(addr).expect("connects");
    write!(stream, "GET {path} HTTP/1.1\r\n\r\n").expect("sends");
    let mut response = String::new();
    stream.read_to_string(&mut response).expect("reads");
    response
        .split_once("\r\n\r\n")
        .map(|(_, body)| body.to_owned())
        .unwrap_or_default()
}

#[test]
fn a_link_that_does_not_open_exits_start_failed() {
    let output = Command::new(PILOT)
        .args([
            "--link",
            "serial:/dev/no-such-port:921600",
            "--no-metadata",
            "--http-bind",
            &free_tcp(),
        ])
        .output()
        .expect("runs");
    check!(output.status.code() == Some(i32::from(EXIT_START_FAILED)));
    check!(String::from_utf8_lossy(&output.stderr).contains("failed to open link"));
}

#[test]
fn a_malformed_command_line_exits_two() {
    let output = Command::new(PILOT)
        .args(["--link", "tcp:1,2"])
        .output()
        .expect("runs");
    check!(output.status.code() == Some(2));
}

/// A flight controller on UDP heartbeats the pilot; the pilot reports it connected on stdout
/// and `/status`, then SIGTERM stops it: exit 0, the flight log flushed with what it received,
/// and nothing more sent to the flight controller.
#[test]
fn reports_the_flight_controller_and_stops_cleanly_on_sigterm() {
    let (pilot_addr, fc_addr, http) = (free_udp(), free_udp(), free_tcp());
    let log = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("process-test.log");
    let mut child = Command::new(PILOT)
        .args(["--link", &format!("udp:{pilot_addr},{fc_addr}")])
        .args(["--gcs", &format!("udpout:{}", free_udp())])
        .args(["--http-bind", &http, "--no-metadata", "--json", "--log"])
        .arg(&log)
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .expect("starts");

    // Events, one JSON object a line, read on a thread so the test can time out.
    let stdout = child.stdout.take().expect("piped");
    let (lines_tx, lines) = mpsc::channel();
    thread::spawn(move || {
        for line in BufReader::new(stdout).lines().map_while(Result::ok) {
            let _ = lines_tx.send(line);
        }
    });

    let mut fc = UdpLink::bind(&fc_addr, &pilot_addr).expect("binds");
    let mut buf = [0u8; MAX_FRAME_LEN];
    let deadline = Instant::now() + WAIT;
    let mut events = Vec::new();
    while !events
        .iter()
        .any(|e: &serde_json::Value| e["event"] == "connected")
    {
        assert!(Instant::now() < deadline, "no connected event: {events:?}");
        fc.send_message(&heartbeat(), &mut buf).expect("sends");
        while let Ok(line) = lines.recv_timeout(Duration::from_millis(50)) {
            events.push(serde_json::from_str(&line).expect("one JSON object a line"));
        }
    }
    check!(events[0]["event"] == "source");
    check!(events[0]["to"] == "gcs");

    let status: serde_json::Value =
        serde_json::from_str(&get(&http, "/status")).expect("JSON status");
    check!(status["fc"]["link_ok"] == false);
    check!(status["active_source"] == "gcs");
    let page: serde_json::Value =
        serde_json::from_str(&get(&http, "/events?since=1")).expect("JSON events");
    check!(page["events"][0]["event"] == "connected");

    terminate(&child);
    let exit = child.wait().expect("exits");
    check!(exit.code() == Some(i32::from(EXIT_STOPPED)));

    // With no ground station alive, the pilot sent its param listing and no control.
    thread::sleep(Duration::from_millis(300));
    let mut after = Vec::new();
    while let Ok(Some(uplink)) = fc.recv_message::<Uplink>(&mut buf) {
        after.push(uplink);
    }
    check!(
        after.iter().all(|u| matches!(u, Uplink::Param(_))),
        "no control from a pilot with no ground station: {after:?}"
    );

    let mut bytes = std::fs::read(&log).expect("log written");
    let entries: Vec<_> = flight_log::frames(&mut bytes).collect();
    assert!(let Some(Ok(LogEntry::Header(header))) = entries.first());
    check!(header.writer.as_str().starts_with("stable-flight-pilot "));
    check!(entries[1..].contains(&Ok(LogEntry::Downlink(heartbeat()))));
}

/// A second signal before the first one's stop finished exits at once. The pilot is stopped
/// while both arrive, so both are pending before either is taken; two different signals, since a
/// second SIGTERM pending would merge with the first. Repeated: on Linux the two can land on two
/// threads at once, and a single try caught a pilot that lost the second only some of the time.
#[test]
fn a_second_signal_exits_forced() {
    for attempt in 0..SIGNAL_TRIES {
        check!(
            stop_with_two_signals() == Some(i32::from(EXIT_FORCED)),
            "attempt {attempt}"
        );
    }
}

const SIGNAL_TRIES: usize = 10;

/// Starts a pilot, sends it SIGTERM and SIGINT together, and returns its exit status.
fn stop_with_two_signals() -> Option<i32> {
    let http = free_tcp();
    let mut child = Command::new(PILOT)
        .args(["--link", &format!("udp:{},{}", free_udp(), free_udp())])
        .args(["--gcs", &format!("udpout:{}", free_udp())])
        .args(["--http-bind", &http, "--no-metadata"])
        .stderr(Stdio::null())
        .spawn()
        .expect("starts");
    // Serving HTTP means the signal handlers are in: they install first.
    let deadline = Instant::now() + WAIT;
    while TcpStream::connect(&http).is_err() {
        assert!(Instant::now() < deadline, "the HTTP server never came up");
        thread::sleep(Duration::from_millis(20));
    }

    signal(&child, "STOP");
    signal(&child, "TERM");
    signal(&child, "INT");
    signal(&child, "CONT");

    child.wait().expect("exits").code()
}
