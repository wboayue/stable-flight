use std::time::Duration;

use assert2::check;
use stable_flight::guidance::copter::{CopterGuidance, CopterGuidanceConfig};
use stable_flight::mixers::TableMixer;
use stable_flight::stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig};
use stable_flight::testing::{ConstantCommander, NullVehicle};
use stable_flight::{Command, ControlInput, FlightLoop, TelemetryRecord};
use stable_flight_link::flight_log::{LogHeader, LogWriter};
use stable_flight_link::loopback::Loopback;
use stable_flight_link::publisher::{LinkPublisher, LinkPublisherConfig};
use stable_flight_link::{MAX_FRAME_LEN, RecvMessage, StatusText};
use stable_flight_sitl::recorder::{CopterColumns, CsvRecorder};

use super::*;

/// The ticks of the records a sink saw.
#[derive(Default)]
struct Ticks(Vec<u32>);

impl TelemetryPublisher for Ticks {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.0.push(record.tick);
    }
}

#[test]
fn finds_the_record_interval_and_the_records_lost() {
    // (case, record ticks, expected interval, expected lost)
    let cases: [(&str, &[u32], Option<u32>, u32); 6] = [
        ("none", &[], None, 0),
        ("one", &[7], None, 0),
        ("steady, after the first", &[0, 4, 9, 14, 19], Some(5), 0),
        ("one lost", &[0, 5, 10, 20, 25], Some(5), 1),
        ("a tie takes the shorter", &[0, 5, 15, 30], Some(5), 3),
        ("across the wrap", &[u32::MAX - 4, 0, 5, 15], Some(5), 1),
    ];
    for (case, ticks, interval, lost) in cases {
        let found = most_common_gap(ticks);
        check!(found == interval, "{case}");
        check!(
            found.map_or(0, |i| lost_records(ticks, i)) == lost,
            "{case}"
        );
    }
}

/// A log's frames sorted: the header named, records replayed in order, other messages and bad
/// frames counted, a frame of another protocol version named.
#[test]
fn sums_up_what_the_log_holds() {
    let status = Downlink::Status(StatusText::try_from("armed").expect("fits"));
    let mut log =
        LogWriter::new(Vec::new(), &LogHeader::new("link_pilot abc", 42)).expect("header written");
    log.write(&status).expect("written");
    let mut bytes = log.into_inner();
    // A frame cut short, then one under the next protocol version.
    bytes.extend_from_slice(&[0x05, 0x01, 0x02, 0x00]);
    bytes.extend(frame_at_version(PROTOCOL_VERSION + 1, b"payload"));

    let summary = replay(&mut bytes, &mut ());

    check!(summary.writer.as_deref() == Some("link_pilot abc"));
    check!(summary.started_unix_ms == Some(42));
    check!((summary.records, summary.messages, summary.bad_frames) == (0, 1, 2));
    check!(summary.other_version == Some(PROTOCOL_VERSION + 1));
    check!(summary.json()["other_version"] == PROTOCOL_VERSION + 1);
}

/// A loop's records, sent at the record interval over the link and saved by a companion's log
/// writer, replay into the same CSV rows a recorder on the loop wrote for those ticks, the
/// time column aside (loop time against the host clock).
#[test]
fn a_logged_flight_replays_into_the_rows_a_live_recorder_wrote() {
    const DT: Duration = Duration::from_millis(4);
    const TICKS: usize = 200;
    let loopback = Loopback::<64>::new();
    let (fc, mut companion) = loopback.split();
    let link = LinkPublisher::new(
        fc,
        LinkPublisherConfig {
            record_interval: Some(DT * 10),
            ..LinkPublisherConfig::default()
        },
    );
    let live = CsvRecorder::new(Some(Vec::new()), CopterColumns).expect("header written");
    let mut flight_loop = FlightLoop::new(
        ConstantCommander::new(Command::new(true, ControlInput::default())),
        NullVehicle::new(),
        CopterGuidance::new(CopterGuidanceConfig::default()),
        CopterStabilizer::new(CopterStabilizerConfig::default()),
        TableMixer::quad_x(),
        (link, live),
    );
    let mut log = LogWriter::new(Vec::new(), &LogHeader::new("test", 0)).expect("header");
    flight_loop.prime();
    let mut buf = [0u8; MAX_FRAME_LEN];
    for _ in 0..TICKS {
        flight_loop.step(DT);
        while let Some(message) = companion
            .recv_message::<Downlink>(&mut buf)
            .expect("a valid frame")
        {
            log.write(&message).expect("written");
        }
    }
    let (.., (_, live)) = flight_loop.into_parts();
    let live = String::from_utf8(live.into_writer().expect("a writer")).expect("UTF-8");
    let live_rows: Vec<&str> = live.lines().skip(1).collect();

    let mut bytes = log.into_inner();
    let mut replayed =
        CsvRecorder::on_loop_time(Some(Vec::new()), CopterColumns).expect("header written");
    let mut ticks = Ticks::default();
    let summary = replay(&mut bytes.clone(), &mut ticks);
    replay(&mut bytes, &mut replayed);
    let replayed = String::from_utf8(replayed.into_writer().expect("a writer")).expect("UTF-8");

    check!(summary.records == ticks.0.len());
    check!(summary.records >= TICKS / 10);
    check!(summary.lost_records == 0);
    check!(summary.bad_frames == 0);
    let without_time = |row: &str| row.split_once(',').expect("a time column").1.to_owned();
    for (row, &tick) in replayed.lines().skip(1).zip(&ticks.0) {
        let tick = tick as usize;
        check!(
            without_time(row) == without_time(live_rows[tick]),
            "tick {tick}"
        );
        let time_s: f64 = row
            .split(',')
            .next()
            .expect("a time")
            .parse()
            .expect("a number");
        approx::assert_relative_eq!(time_s, (DT * tick as u32).as_secs_f64(), epsilon = 1e-4);
    }
}

/// A frame as protocol `version` would write one: version byte, `payload`, CRC, COBS, delimiter.
fn frame_at_version(version: u8, payload: &[u8]) -> Vec<u8> {
    let mut raw = vec![version];
    raw.extend_from_slice(payload);
    let crc = crc::Crc::<u16, crc::NoTable>::new(&crc::CRC_16_IBM_3740).checksum(&raw);
    raw.extend_from_slice(&crc.to_le_bytes());
    let mut frame = cobs::encode_vec(&raw);
    frame.push(0);
    frame
}
