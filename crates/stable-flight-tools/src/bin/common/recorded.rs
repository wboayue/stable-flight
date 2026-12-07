//! Recordings made by the simulator recorder (`stable_flight_sitl::recorder::CsvRecorder`), for
//! the tools' tests: each test that includes this file reads the CSV a column set writes today,
//! not a hand-written header that can fall behind it.

use std::time::Duration;

use stable_flight::testing::RecordedTick;
use stable_flight::{
    ActuatorCommand, AttitudeSetpoint, Command, ControlOutput, FailsafeState, FlightMode,
    FlightModeReport, Saturation, Setpoint, TelemetryPublisher, Vec3, VehicleState,
};
use stable_flight_sitl::recorder::{Columns, CsvRecorder};

/// An armed tick in `mode` at `position_m` (NED from the origin, `z` the altitude up), flown by a
/// failsafe's fallback with the pitch rate loop saturated: every loop field set.
pub fn tick(mode: FlightMode, position_m: Vec3) -> RecordedTick {
    let mut saturation = Saturation::default();
    saturation.moments[1] = true;
    RecordedTick {
        dt: Duration::from_millis(4),
        elapsed: Duration::from_millis(7),
        armed: true,
        command: Command::default(),
        setpoint: Setpoint::Attitude(AttitudeSetpoint::default()),
        state: VehicleState {
            position_m,
            ..Default::default()
        },
        control: ControlOutput::default(),
        actuators: ActuatorCommand::default(),
        saturation,
        failsafe: Some(FailsafeState::Fallback),
        flight_mode: FlightModeReport {
            mode,
            ..Default::default()
        },
        wind: None,
        landed: None,
    }
}

/// The CSV `columns` write for `ticks`.
pub fn csv<C: Columns>(columns: C, ticks: &[RecordedTick]) -> String {
    let mut recorder = CsvRecorder::new(Some(Vec::new()), columns).expect("header written");
    for tick in ticks {
        recorder.publish(&tick.as_record());
    }
    String::from_utf8(recorder.into_writer().expect("a writer")).expect("UTF-8")
}
