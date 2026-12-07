//! Files written beside a recording: what a run reports as data rather than log lines.
//!
//! A sidecar sits next to the `--record <path>` CSV, at that path with its extension swapped for
//! the sidecar's kind: `run-3.csv` gives `run-3.summary.json`. A `*.csv` glob over the
//! recordings never matches one. Kinds:
//!
//! | Kind | Holds | Written by |
//! |---|---|---|
//! | `summary.json` | the runner's ticks, rate, stalls, and slow stretches | [`RunSummary`](crate::runner::RunSummary) |
//! | `meta.json` | the build, example, arguments, airframe, and changed params | [`RunMeta`](crate::recorder::RunMeta) |
//!
//! The format, for every kind:
//!
//! - A `.json` sidecar is one compact JSON object; a stream is JSON Lines (`.jsonl`), one object
//!   per line.
//! - Keys are snake_case, and a physical quantity carries its unit suffix (`elapsed_s`,
//!   `average_hz`). A value that doesn't exist is `null`.
//! - Numbers are rounded to 3 decimals ([`rounded`]): an `f32` widened as is would print its
//!   binary error (412.29998779296875). A param value is the exception: it is a setting to
//!   reproduce, so it is written as its `f32`, whose shortest round-trip form has no binary
//!   error.
//! - Adding a key isn't breaking; renaming or removing one is.
//!
//! No `--record` means no sidecar. A failed write loses diagnostics, not flight: callers log it
//! rather than panic.
//!
//! # Examples
//!
//! ```no_run
//! use stable_flight_sitl::sidecar;
//!
//! let record: Option<&str> = Some("run.csv"); // `--record`
//! let written = sidecar::write_json(record, "summary.json", &[1, 2, 3]).expect("written");
//! assert_eq!(written.as_deref(), Some(std::path::Path::new("run.summary.json")));
//! ```

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};

use serde::Serialize;

#[cfg(test)]
mod tests;

/// The path of the `kind` sidecar (e.g. `"summary.json"`) beside the recording at `record`:
/// `record` with its extension, if any, replaced by `kind`.
///
/// # Examples
///
/// ```
/// use std::path::Path;
/// use stable_flight_sitl::sidecar;
///
/// let path = sidecar::path(Path::new("flights/run-3.csv"), "summary.json");
/// assert_eq!(path, Path::new("flights/run-3.summary.json"));
/// ```
pub fn path(record: &Path, kind: &str) -> PathBuf {
    record.with_extension(kind)
}

/// Writes `value` as one line of compact JSON to the `kind` sidecar beside `record`, replacing
/// any earlier file, and returns its path; with no `record`, writes nothing and returns `None`.
///
/// # Errors
///
/// Returns the I/O error when the file can't be created or written, or `value` can't be
/// serialized (e.g. a map with non-string keys).
///
/// # Examples
///
/// ```
/// use stable_flight_sitl::sidecar;
///
/// // No `--record` given: nothing written.
/// assert!(sidecar::write_json(None::<&str>, "summary.json", &0).expect("no file").is_none());
/// ```
pub fn write_json(
    record: Option<impl AsRef<Path>>,
    kind: &str,
    value: &impl Serialize,
) -> io::Result<Option<PathBuf>> {
    let Some(record) = record else {
        return Ok(None);
    };
    let path = path(record.as_ref(), kind);
    let mut out = BufWriter::new(File::create(&path)?);
    serde_json::to_writer(&mut out, value)?;
    out.write_all(b"\n")?;
    out.flush()?;
    Ok(Some(path))
}

/// `value` rounded to 3 decimals (ms, mm, mHz), or `None` when it isn't finite: a sidecar writes
/// `None` as `null`.
///
/// # Examples
///
/// ```
/// use stable_flight_sitl::sidecar::rounded;
///
/// assert_eq!(rounded(249.87654), Some(249.877));
/// assert_eq!(rounded(f64::NAN), None);
/// ```
pub fn rounded(value: f64) -> Option<f64> {
    value
        .is_finite()
        .then(|| (value * 1e3).round() / 1e3)
        .filter(|rounded| rounded.is_finite())
}
