//! Placeholder pipeline components until real sensors, ESCs, and a transmitter are wired in.
//! They let the full `FlightLoop` run on target so its timing and flash cost are real:
//! the command, sensor readings, and motor commands pass through [`black_box`], so the optimizer
//! can't fold the pipeline (or the guidance paths a constant command never takes) away. The core
//! `testing` doubles aren't reused: that feature is dev-only and carries formatting code.

use core::hint::black_box;
use core::time::Duration;

use stable_flight::estimation::{BaroSample, ImuSample, MagSample, SensorFrame, Sensors};
use stable_flight::{Actuator, ActuatorCommand, GRAVITY, Vec3};
#[cfg(not(feature = "link-native"))]
use stable_flight::{Command, Commander, ControlInput, VehicleState};

/// Whether [`HoldCommander`] arms: only with the `bench-armed` feature.
#[cfg(not(feature = "link-native"))]
const HOLD_ARMED: bool = cfg!(feature = "bench-armed");

/// Always commands zero throttle, level; disarmed unless built with `bench-armed`, which
/// makes every tick run guidance, the stabilizer, and the mixer so the loop's timing is real.
/// `arm` passes through [`black_box`], so both builds link the full pipeline and flash cost
/// is the same. Flies only without `link-native`, which flies the link's commands over a hold.
/// TODO(#134): replace with a receiver-driven commander.
#[cfg(not(feature = "link-native"))]
pub struct HoldCommander;

#[cfg(not(feature = "link-native"))]
impl Commander for HoldCommander {
    fn next_command(&mut self, _dt: f32, _current_state: &VehicleState) -> Command {
        black_box(Command::new(HOLD_ARMED, ControlInput::default()))
    }
}

/// Reads every sensor level, at rest, and pointing north, so the board estimator aligns and
/// runs its whole update each tick. TODO(#133): replace with the board's IMU, barometer, and
/// magnetometer drivers.
pub struct HeldSensors;

impl Sensors for HeldSensors {
    fn sample(&mut self, _dt: Duration) -> SensorFrame {
        black_box(SensorFrame {
            imu: Some(ImuSample {
                gyro_radps: Vec3::zeros(),
                specific_force_mps2: Vec3::new(0.0, 0.0, -GRAVITY),
            }),
            baro: Some(BaroSample { altitude_m: 0.0 }),
            mag: Some(MagSample {
                field_ut: Vec3::new(20.0, 0.0, 45.0),
            }),
            // TODO(#129): the receiver's driver.
            gnss: None,
        })
    }
}

/// Discards motor commands. Replaced by the ESC (PWM/DShot) output driver.
pub struct NullActuator;

impl Actuator for NullActuator {
    fn actuate(&mut self, actuator_command: &ActuatorCommand) {
        black_box(actuator_command);
    }
}
