//! Answers the link's diagnostics requests (`link-native`): a health report with the flight
//! loop's and the IMU's timing, and no crash record or reboot yet. TODO(#805): the full report
//! (every task and bus), the crash record, and reboot.

use core::sync::atomic::Ordering;

use rtic_monotonics::systick::prelude::*;
use stable_flight::estimation::Estimator;
use stable_flight_link::diagnostics::{
    BusHealth, BusId, DiagnosticsReply, DiagnosticsRequest, FirmwareVersion, HealthReport,
    LinkHealth, RebootReply, TaskHealth, TaskId,
};

use crate::{
    CYCLES_PER_US, Flight, IMU_ERRORS, IMU_READS, IMU_READS_LAST_SECOND, IMU_RESTARTS,
    LOOP_RATE_HZ, MAX_IMU_CYCLES, MAX_TICK_CYCLES, Mono, OVERRUNS, Poller, TICKS,
    TICKS_LAST_SECOND, imu,
};

/// The reply to `request`.
pub fn answer(request: DiagnosticsRequest, flight: &Flight, poller: &Poller) -> DiagnosticsReply {
    match request {
        DiagnosticsRequest::Health => DiagnosticsReply::Health(health(flight, poller)),
        DiagnosticsRequest::CrashReport => DiagnosticsReply::CrashReport(None),
        DiagnosticsRequest::Reboot { .. } => DiagnosticsReply::Reboot(RebootReply::Unsupported),
    }
}

fn health(flight: &Flight, poller: &Poller) -> HealthReport {
    let fused = flight.vehicle().source();
    let load = |counter: &core::sync::atomic::AtomicU32| counter.load(Ordering::Relaxed);
    let mut tasks = stable_flight_link::heapless::Vec::new();
    // Two rows into an empty list of `MAX_TASKS` (6) always fit.
    let _ = tasks.push(TaskHealth {
        task: TaskId::FlightLoop,
        runs: load(&TICKS),
        target_rate_hz: LOOP_RATE_HZ as u16,
        rate_hz: load(&TICKS_LAST_SECOND) as f32,
        // From the IMU read that completed the tick's sample to the step's end (#322).
        max_run_us: load(&MAX_TICK_CYCLES) / CYCLES_PER_US,
        overruns: load(&OVERRUNS),
        slips: 0,
    });
    let _ = tasks.push(TaskHealth {
        task: TaskId::Imu,
        runs: load(&IMU_READS),
        target_rate_hz: imu::ODR.hz() as u16,
        rate_hz: load(&IMU_READS_LAST_SECOND) as f32,
        max_run_us: load(&MAX_IMU_CYCLES) / CYCLES_PER_US,
        overruns: 0,
        // A restart is a read that came 10 or more periods late.
        slips: load(&IMU_RESTARTS),
    });
    let mut buses = stable_flight_link::heapless::Vec::new();
    let _ = buses.push(BusHealth {
        bus: BusId::Spi(1),
        transactions: load(&IMU_READS),
        errors: load(&IMU_ERRORS),
    });
    let telemetry = flight.telemetry();
    HealthReport {
        uptime_ms: Mono::now().duration_since_epoch().as_millis(),
        firmware_version: FirmwareVersion::try_from(env!("CARGO_PKG_VERSION")).unwrap_or_default(),
        estimator: fused.estimator().health(),
        sensors: fused.sensor_stats().report(),
        tasks,
        buses,
        link: LinkHealth::new(
            poller.received(),
            telemetry.frames_sent(),
            telemetry.send_errors(),
        ),
        ..HealthReport::default()
    }
}
