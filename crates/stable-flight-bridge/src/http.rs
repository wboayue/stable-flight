//! A minimal HTTP server for the metadata QGC downloads, the flight controller's diagnostics,
//! and the host's own routes: see `serve` and [`Routes`].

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

/// A status line, such as `"200 OK"`, and a JSON body.
pub type Response = (&'static str, Vec<u8>);

/// Routes a host adds to the bridge's HTTP server
/// ([`BridgeArgs::start`](crate::BridgeArgs::start)), answered on the server's thread, one
/// request at a time.
///
/// # Examples
///
/// ```
/// use stable_flight_bridge::http::{Response, Routes};
///
/// struct Status;
///
/// impl Routes for Status {
///     fn route(&self, method: &str, path: &str, _query: &str) -> Option<Response> {
///         (method == "GET" && path == "/status").then(|| ("200 OK", br#"{"ok":true}"#.to_vec()))
///     }
/// }
///
/// assert!(Status.route("GET", "/status", "").is_some());
/// assert!(Status.route("GET", "/other", "").is_none());
/// ```
pub trait Routes: Send + 'static {
    /// The response to `method` on `path`, with `query` the text after `?` (empty without one);
    /// `None` leaves the request to the bridge's own routes, then `404`.
    fn route(&self, method: &str, path: &str, query: &str) -> Option<Response>;
}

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
/// - `routes`, the host's, answer before any of these.
/// - Any other path is `404`, and a listed path with another method `405`.
///
/// Every error's body is `{"error": "<why>"}`.
pub(crate) fn serve(
    listener: TcpListener,
    files: Files,
    diagnostics: Option<DiagnosticsClient>,
    routes: Option<Box<dyn Routes>>,
) -> io::Result<JoinHandle<()>> {
    let files = Arc::new(files);
    thread::Builder::new()
        .name("bridge-http".into())
        .spawn(move || {
            for stream in listener.incoming() {
                match stream {
                    Ok(stream) => {
                        let served = Served {
                            files: &files,
                            diagnostics: diagnostics.as_ref(),
                            routes: routes.as_deref(),
                        };
                        if let Err(e) = respond(stream, &served) {
                            debug!("HTTP request failed: {e}");
                        }
                    }
                    Err(e) => warn!("HTTP server accept failed: {e}"),
                }
            }
        })
}

/// What the server answers from.
struct Served<'a> {
    files: &'a [(String, Vec<u8>)],
    diagnostics: Option<&'a DiagnosticsClient>,
    routes: Option<&'a dyn Routes>,
}

/// Reads one request from `stream` and answers it from `served`.
fn respond(stream: TcpStream, served: &Served<'_>) -> io::Result<()> {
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
    let (method, target) = (parts.next().unwrap_or(""), parts.next().unwrap_or(""));
    let (path, query) = target.split_once('?').unwrap_or((target, ""));
    let (status, body) = route(method, path, query, served);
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

/// The status line and body for `method` on `path`, with `query` after its `?`.
fn route(method: &str, path: &str, query: &str, served: &Served<'_>) -> Response {
    if let Some(response) = served
        .routes
        .and_then(|routes| routes.route(method, path, query))
    {
        return response;
    }
    if let Some(client) = served.diagnostics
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
    match served.files.iter().find(|(p, _)| p == path) {
        Some((_, body)) => ("200 OK", body.clone()),
        None => ("404 Not Found", error_body(&format!("no {path} here"))),
    }
}

/// `405`, saying which method the path takes.
pub fn method_not_allowed(takes: &str) -> Response {
    let why = format!("this path takes {takes}");
    ("405 Method Not Allowed", error_body(&why))
}

/// `{"error": "<why>"}`, the body of every error response.
pub fn error_body(why: &str) -> Vec<u8> {
    serde_json::json!({ "error": why }).to_string().into_bytes()
}

/// The status line and JSON body for a diagnostics answer.
fn diagnostics_response(answer: DiagnosticsAnswer) -> Response {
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
