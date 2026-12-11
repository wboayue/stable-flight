//! `stable-flight-bridge`: runs on the companion computer (or a laptop) and translates between a
//! Stable Flight flight controller's native link and MAVLink, so a ground station such as QGC
//! can connect to it. Usage and scope: the crate README.
//!
//! ```text
//! cargo run -p stable-flight-bridge
//! cargo run -p stable-flight-bridge -- --gcs udpout:192.168.1.20:14550
//! cargo run -p stable-flight-bridge -- --link serial:/dev/ttyACM0:921600
//! cargo run -p stable-flight-bridge -- --origin 47.6,-122.3,56
//! cargo run -p stable-flight-bridge -- --vehicle-type tailsitter
//! cargo run -p stable-flight-bridge -- --http-bind 0.0.0.0:14580 --http-url http://192.168.1.30:14580
//! ```

use std::fs::File;
use std::io::{BufWriter, Write};
use std::net::TcpListener;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use clap::Parser;
use env_logger::Builder;
use log::info;
use mavlink::common::MavMessage;
use mavlink::{MavConnection, MavlinkVersion};
use stable_flight_link::flight_log::{LogHeader, LogWriter};
use stable_flight_link::udp::{DEFAULT_BRIDGE_ADDR, DEFAULT_FC_ADDR};
use stable_flight_mavlink::{DEFAULT_ORIGIN, FlatEarth};

mod autotune;
mod bridge;
mod cli;
mod commands;
mod connect;
mod diagnostics;
mod encode;
mod http;
mod idle;
mod interval;
mod link;
mod metadata;
mod outbox;
mod params;
mod pump;
mod setpoints;
mod state;
#[cfg(test)]
mod test_support;
#[cfg(test)]
mod tests;
mod vehicle;

use bridge::{Bridge, BridgeConfig};
use cli::{parse_origin, parse_speed};
use diagnostics::DiagnosticsClient;
use idle::IdleBackoff;
use link::LinkAddr;
use metadata::{ComponentMetadata, MetadataFiles, base_url, copter_params};
use pump::Pump;
use setpoints::ThrottleMode;
use vehicle::VehicleKind;

/// How long the HTTP server waits for the pump's answer to a diagnostics request: past the
/// bridge's own reply timeout, so a slow flight controller reads as a timeout, not a stalled
/// bridge.
const DIAGNOSTICS_WAIT: Duration = Duration::from_secs(3);

/// Bridges a flight controller's native link to a MAVLink ground station.
#[derive(Parser)]
#[command(version)]
struct Args {
    /// The flight controller's link: `serial:<path>:<baud>` (the board's USB port, e.g.
    /// serial:/dev/ttyACM0:921600) or `udp:<bind>,<peer>` [default: udp:LINK_BIND,LINK_PEER].
    #[arg(long, conflicts_with_all = ["link_bind", "link_peer"])]
    link: Option<LinkAddr>,
    /// Local address the link listens on, over UDP.
    #[arg(long, default_value = DEFAULT_BRIDGE_ADDR)]
    link_bind: String,
    /// The flight controller's link address, over UDP.
    #[arg(long, default_value = DEFAULT_FC_ADDR)]
    link_peer: String,
    /// Ground station connection, as a `mavlink::connect` address.
    #[arg(long, default_value = "udpout:127.0.0.1:14550")]
    gcs: String,
    /// Where the flight controller's local origin is on the earth, as `lat,lon,alt` (degrees,
    /// degrees, meters above sea level), for global position and home [default: 34.884389,-120.4035,0].
    #[arg(long, value_parser = parse_origin, allow_hyphen_values = true)]
    origin: Option<FlatEarth>,
    /// Send no global position or home.
    #[arg(long, conflicts_with = "origin")]
    no_origin: bool,
    /// Local address the HTTP server (param metadata, diagnostics) listens on (0.0.0.0:14580 for
    /// QGC on another machine).
    #[arg(long, default_value = "127.0.0.1:14580")]
    http_bind: String,
    /// Base URL QGC fetches the param metadata from, as QGC reaches this machine; required with
    /// an all-interfaces --http-bind [default: http://HTTP_BIND].
    #[arg(long)]
    http_url: Option<String>,
    /// Speed cap, in m/s, for position targets from offboard apps (`SET_POSITION_TARGET_LOCAL_NED`
    /// carries none).
    #[arg(long, default_value = "5", value_parser = parse_speed)]
    offboard_speed: f32,
    /// The airframe, as the ground station sees it: its type, a VTOL's state and transition
    /// command, and a tailsitter's hover attitude.
    #[arg(long, value_enum, default_value_t = VehicleKind::Copter)]
    vehicle_type: VehicleKind,
    /// What the joystick's throttle means: `climb`, a climb rate with centered holding the
    /// height (QGC's virtual joystick, whose throttle springs to center); `thrust`, collective
    /// thrust (a stick that stays where it's left).
    #[arg(long, value_enum, default_value_t = ThrottleMode::Climb)]
    throttle: ThrottleMode,
    /// Serve no param metadata: QGC lists the params without descriptions, units, or ranges.
    #[arg(long, conflicts_with_all = ["http_url"])]
    no_metadata: bool,
    /// Save everything the flight controller sends to this flight log
    /// (`stable_flight_link::flight_log`; `log_to_csv` reads it).
    #[arg(long)]
    log: Option<PathBuf>,
}

impl Args {
    /// `--link`, or the UDP link `--link-bind` and `--link-peer` name.
    fn link_addr(&self) -> LinkAddr {
        self.link.clone().unwrap_or_else(|| LinkAddr::Udp {
            bind: self.link_bind.clone(),
            peer: self.link_peer.clone(),
        })
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    Builder::new()
        .filter_level(log::LevelFilter::Info)
        .parse_default_env()
        .format_timestamp_millis()
        .init();

    let args = Args::parse();
    let earth = match (args.no_origin, args.origin) {
        (true, _) => None,
        (false, Some(earth)) => Some(earth),
        (false, None) => Some(FlatEarth::new(DEFAULT_ORIGIN)?),
    };

    let link = args.link_addr();
    let (link_rx, link_tx) = link
        .open()
        .map_err(|e| format!("failed to open link {link}: {e}"))?;
    let mut gcs = mavlink::connect::<MavMessage>(&args.gcs)
        .map_err(|e| format!("failed to open ground station connection {}: {e}", args.gcs))?;
    gcs.set_protocol_version(MavlinkVersion::V2);
    info!("bridging link {link} with ground station {}", args.gcs);

    let (metadata, files) = if args.no_metadata {
        (None, Vec::new())
    } else {
        let url = base_url(&args.http_bind, args.http_url.as_deref()).map_err(|e| e.to_string())?;
        let (metadata, files) = metadata_files(&url)?;
        (Some(metadata), files)
    };
    let (diagnostics, diagnostics_calls) = DiagnosticsClient::new(DIAGNOSTICS_WAIT);
    let listener = TcpListener::bind(&args.http_bind)
        .map_err(|e| format!("failed to open HTTP server on {}: {e}", args.http_bind))?;
    http::serve(listener, files, Some(diagnostics))?;
    info!(
        "serving diagnostics at http://{}/diagnostics/",
        args.http_bind
    );

    let pump = Pump::new(
        link_rx,
        link_tx,
        Box::new(gcs),
        Bridge::new(BridgeConfig {
            vehicle: args.vehicle_type,
            earth,
            metadata,
            offboard_speed_mps: args.offboard_speed,
            throttle: args.throttle,
            ..BridgeConfig::default()
        }),
    )
    .with_diagnostics(diagnostics_calls);
    let mut pump = match &args.log {
        Some(path) => {
            let file = File::create(path)
                .map_err(|e| format!("failed to create log {}: {e}", path.display()))?;
            let header =
                LogHeader::now(concat!("stable-flight-bridge ", env!("CARGO_PKG_VERSION")));
            info!(
                "logging the flight controller's messages to {}",
                path.display()
            );
            let out: Box<dyn Write> = Box::new(BufWriter::new(file));
            pump.with_log(LogWriter::new(out, &header)?)
        }
        None => pump,
    };
    let mut backoff = IdleBackoff::default();
    loop {
        let activity = pump.step(Instant::now());
        std::thread::sleep(backoff.next(&activity));
    }
}

/// Builds the copter's param metadata with URIs under `url`: what `COMPONENT_METADATA` points
/// QGC to, and the files for the HTTP server.
fn metadata_files(
    url: &str,
) -> Result<(ComponentMetadata, http::Files), Box<dyn std::error::Error>> {
    let files = MetadataFiles::build(url, copter_params())?;
    let metadata = files.component_metadata();
    info!("serving param metadata at {}", files.general_uri);
    Ok((
        metadata,
        vec![
            (files.general.path, files.general.bytes),
            (files.parameters.path, files.parameters.bytes),
        ],
    ))
}
