//! Reads a flight log (`stable_flight_link::flight_log`) back: replays its records into a
//! [`TelemetryPublisher`] (a CSV recorder, for `log_to_csv`) and sums up what the log holds.
//!
//! # Examples
//!
//! ```
//! use stable_flight_link::flight_log::{LogHeader, LogWriter};
//! use stable_flight_link::{Downlink, StatusText};
//! use stable_flight_tools::flight_log::replay;
//!
//! let mut log = LogWriter::new(Vec::new(), &LogHeader::new("test", 0)).unwrap();
//! log.write(&Downlink::Status(StatusText::try_from("armed").unwrap())).unwrap();
//! let mut bytes = log.into_inner();
//!
//! let summary = replay(&mut bytes, &mut ());
//! assert_eq!((summary.records, summary.messages), (0, 1));
//! assert_eq!(summary.writer.as_deref(), Some("test"));
//! ```

use std::collections::BTreeMap;

use serde_json::{Value, json};
use stable_flight::TelemetryPublisher;
use stable_flight_link::flight_log::{self, LogEntry};
use stable_flight_link::{DecodeError, Downlink, PROTOCOL_VERSION};

use crate::report::json_number;

#[cfg(test)]
mod tests;

/// What a flight log held.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LogSummary {
    /// The header's writer; `None` when the first frame wasn't a readable header.
    pub writer: Option<String>,
    /// The header's start, in ms since the Unix epoch.
    pub started_unix_ms: Option<u64>,
    /// Telemetry records replayed.
    pub records: usize,
    /// Other downlink messages (heartbeats, state, status text, params).
    pub messages: usize,
    /// Frames that didn't decode: corrupted, cut short, or of another protocol version.
    pub bad_frames: usize,
    /// The protocol version of the first frame written by another one, if any: the log needs
    /// the build that reads it ([`writer`](Self::writer)).
    pub other_version: Option<u8>,
    /// The ticks between records the log keeps most often: the record interval in ticks.
    /// `None` with fewer than two records.
    pub record_interval_ticks: Option<u32>,
    /// Records missing from tick gaps longer than the interval: lost on the link or the disk.
    pub lost_records: u32,
    /// From the first record's time to the last's, in s.
    pub span_s: f32,
}

impl LogSummary {
    /// One sentence, for a person.
    pub fn sentence(&self) -> String {
        let interval = self.record_interval_ticks.map_or_else(
            || "no interval".to_owned(),
            |ticks| format!("every {ticks} ticks"),
        );
        let mut sentence = format!(
            "{} records ({interval}) over {:.1} s, {} lost; {} other messages; {} bad frames; written by {}",
            self.records,
            self.span_s,
            self.lost_records,
            self.messages,
            self.bad_frames,
            self.writer.as_deref().unwrap_or("an unknown writer"),
        );
        if let Some(version) = self.other_version {
            sentence.push_str(&format!(
                "; frames of protocol version {version} skipped (this build reads {PROTOCOL_VERSION})"
            ));
        }
        sentence
    }

    /// One JSON object, for a program: the fields by name, with `span_s` rounded to ms.
    pub fn json(&self) -> Value {
        json!({
            "writer": self.writer,
            "started_unix_ms": self.started_unix_ms,
            "records": self.records,
            "messages": self.messages,
            "bad_frames": self.bad_frames,
            "other_version": self.other_version,
            "record_interval_ticks": self.record_interval_ticks,
            "lost_records": self.lost_records,
            "span_s": json_number(self.span_s),
        })
    }
}

/// Decodes `log` in place, publishes each record to `sink` in order, and sums up the log.
pub fn replay(log: &mut [u8], sink: &mut impl TelemetryPublisher) -> LogSummary {
    let mut summary = LogSummary::default();
    let mut ticks = Vec::new();
    let mut times = (None, None);
    for entry in flight_log::frames(log) {
        match entry {
            Ok(LogEntry::Header(header)) => {
                summary.writer = Some(header.writer.as_str().to_owned());
                summary.started_unix_ms = Some(header.started_unix_ms);
            }
            Ok(LogEntry::Downlink(Downlink::Record(record))) => {
                summary.records += 1;
                ticks.push(record.tick);
                times.0.get_or_insert(record.time);
                times.1 = Some(record.time);
                sink.publish(&record.telemetry());
            }
            Ok(LogEntry::Downlink(_)) => summary.messages += 1,
            Err(error) => {
                summary.bad_frames += 1;
                if let DecodeError::Version { got } = error {
                    summary.other_version.get_or_insert(got);
                }
            }
        }
    }
    if let (Some(first), Some(last)) = times {
        summary.span_s = last.saturating_sub(first).as_secs_f32();
    }
    summary.record_interval_ticks = most_common_gap(&ticks);
    summary.lost_records = summary
        .record_interval_ticks
        .map_or(0, |interval| lost_records(&ticks, interval));
    summary
}

/// The tick gap between consecutive records seen most often (the smaller on a tie); `None`
/// with fewer than two records.
fn most_common_gap(ticks: &[u32]) -> Option<u32> {
    let mut counts = BTreeMap::new();
    for pair in ticks.windows(2) {
        *counts
            .entry(pair[1].wrapping_sub(pair[0]))
            .or_insert(0usize) += 1;
    }
    counts
        .into_iter()
        .max_by(|(gap_a, count_a), (gap_b, count_b)| count_a.cmp(count_b).then(gap_b.cmp(gap_a)))
        .map(|(gap, _)| gap)
}

/// The records missing from gaps longer than `interval` ticks: a gap of `n` intervals lost
/// `n - 1`, rounded to the nearest interval.
fn lost_records(ticks: &[u32], interval: u32) -> u32 {
    if interval == 0 {
        return 0;
    }
    ticks
        .windows(2)
        .map(|pair| {
            let gap = u64::from(pair[1].wrapping_sub(pair[0]));
            let intervals = (gap + u64::from(interval / 2)) / u64::from(interval);
            u32::try_from(intervals.saturating_sub(1)).unwrap_or(u32::MAX)
        })
        .fold(0, u32::saturating_add)
}
