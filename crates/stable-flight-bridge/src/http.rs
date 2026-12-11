//! A minimal HTTP server for the metadata QGC downloads and the flight controller's
//! diagnostics: see [`serve`].

use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::Duration;

use log::{debug, warn};
use stable_flight_link::diagnostics::DiagnosticsRequest;

use crate::diagnostics::{DiagnosticsAnswer, DiagnosticsClient, DiagnosticsError};

#[cfg(test)]
mod tests;

/// How long a client may take to send its request or read the response.
const CLIENT_TIMEOUT: Duration = Duration::from_secs(5);
/// Longest request head (request line and headers) read; a longer one is cut off.
const MAX_REQUEST_HEAD: u64 = 8 * 1024;

/// The files a server answers with: URL path → body, all JSON.
pub(crate) type Files = Vec<(String, Vec<u8>)>;

/// The diagnostics routes: path, the method it takes, and the request it sends.
const DIAGNOSTICS_ROUTES: [(&str, &str, DiagnosticsRequest); 5] = [
    ("/diagnostics/health", "GET", DiagnosticsRequest::Health),
    ("/diagnostics/crash", "GET", DiagnosticsRequest::CrashReport),
    (
        "/diagnostics/raw-sensors",
        "GET",
        DiagnosticsRequest::RawSensors,
    ),
    (
        "/diagnostics/reboot",
        "POST",
        DiagnosticsRequest::Reboot {
            to_bootloader: false,
        },
    ),
    (
        "/diagnostics/dfu",
        "POST",
        DiagnosticsRequest::Reboot {
            to_bootloader: true,
        },
    ),
];

/// Serves `files` and, with `diagnostics`, the flight controller's diagnostics on `listener`
/// from a thread of its own, one connection at a time, until the process exits. Every response
/// is JSON and closes its connection.
///
/// - `GET` of a listed file is `200` with the body. QGC fetches a file once per CRC.
/// - The diagnostics routes (`GET /diagnostics/health`, `GET /diagnostics/crash`,
///   `POST /diagnostics/reboot`, `POST /diagnostics/dfu`) send their request over the link and
///   wait for the reply: `200` with the reply (`DiagnosticsReply` as JSON, e.g.
///   `{"Reboot":"Unsupported"}`); `503` with no flight controller on the link, or the bridge
///   not taking requests; `409` with another request in flight, or one of the same kind just
///   timed out (its late reply could answer this one); `504` when the flight
///   controller doesn't reply in time. Serving one connection at a time keeps one request in
///   flight from here.
/// - Any other path is `404`, and a listed path with another method `405`.
///
/// Every error's body is `{"error": "<why>"}`.
pub(crate) fn serve(
    listener: TcpListener,
    files: Files,
    diagnostics: Option<DiagnosticsClient>,
) -> io::Result<JoinHandle<()>> {
    let files = Arc::new(files);
    thread::Builder::new()
        .name("bridge-http".into())
        .spawn(move || {
            for stream in listener.incoming() {
                match stream {
                    Ok(stream) => {
                        if let Err(e) = respond(stream, &files, diagnostics.as_ref()) {
                            debug!("HTTP request failed: {e}");
                        }
                    }
                    Err(e) => warn!("HTTP server accept failed: {e}"),
                }
            }
        })
}

/// Reads one request from `stream` and answers it from `files` or `diagnostics`.
fn respond(
    stream: TcpStream,
    files: &[(String, Vec<u8>)],
    diagnostics: Option<&DiagnosticsClient>,
) -> io::Result<()> {
    stream.set_read_timeout(Some(CLIENT_TIMEOUT))?;
    stream.set_write_timeout(Some(CLIENT_TIMEOUT))?;
    let mut reader = BufReader::new(stream.take(MAX_REQUEST_HEAD));
    let mut request_line = String::new();
    reader.read_line(&mut request_line)?;
    // Drain the headers, up to the blank line, so the client sees its request consumed.
    let mut header = String::new();
    while reader.read_line(&mut header)? > 0 && header.trim_end() != "" {
        header.clear();
    }

    let mut parts = request_line.split_whitespace();
    let (method, path) = (parts.next().unwrap_or(""), parts.next().unwrap_or(""));
    let (status, body) = route(method, path, files, diagnostics);
    debug!("HTTP {method} {path}: {status}");

    let mut stream = reader.into_inner().into_inner();
    write!(
        stream,
        "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        body.len()
    )?;
    stream.write_all(&body)?;
    stream.flush()
}

/// The status line and body for `method` on `path`.
fn route(
    method: &str,
    path: &str,
    files: &[(String, Vec<u8>)],
    diagnostics: Option<&DiagnosticsClient>,
) -> (&'static str, Vec<u8>) {
    if let Some(client) = diagnostics
        && let Some(&(_, takes, request)) = DIAGNOSTICS_ROUTES.iter().find(|r| r.0 == path)
    {
        if method != takes {
            return method_not_allowed(takes);
        }
        return diagnostics_response(client.ask(request));
    }
    if method != "GET" {
        return method_not_allowed("GET");
    }
    match files.iter().find(|(p, _)| p == path) {
        Some((_, body)) => ("200 OK", body.clone()),
        None => ("404 Not Found", error_body(&format!("no {path} here"))),
    }
}

/// `405`, saying which method the path takes.
fn method_not_allowed(takes: &str) -> (&'static str, Vec<u8>) {
    let why = format!("this path takes {takes}");
    ("405 Method Not Allowed", error_body(&why))
}

/// `{"error": "<why>"}`.
fn error_body(why: &str) -> Vec<u8> {
    serde_json::json!({ "error": why }).to_string().into_bytes()
}

/// The status line and JSON body for a diagnostics answer.
fn diagnostics_response(answer: DiagnosticsAnswer) -> (&'static str, Vec<u8>) {
    let error = match answer {
        // A reply has no map keys or other shape JSON can't hold, so it always serializes.
        Ok(reply) => return ("200 OK", serde_json::to_vec(&reply).unwrap_or_default()),
        Err(error) => error,
    };
    let status = match error {
        DiagnosticsError::NoFlightController | DiagnosticsError::BridgeStopped => {
            "503 Service Unavailable"
        }
        DiagnosticsError::Busy | DiagnosticsError::RecentTimeout => "409 Conflict",
        DiagnosticsError::Timeout(_) => "504 Gateway Timeout",
    };
    (status, error_body(&error.to_string()))
}
