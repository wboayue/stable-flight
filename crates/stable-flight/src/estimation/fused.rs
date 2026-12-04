//! Joins sensors and an estimator into the flight loop's state source: see [`Fused`].

use core::time::Duration;

use super::{SensorFrame, Sensors};
use crate::{StateSource, VehicleState};

#[cfg(test)]
mod tests;

/// Fuses sensor readings into the vehicle state.
///
/// An implementor follows the [input policy](https://github.com/wboayue/stable-flight/blob/main/architecture.md#input-policy-no-panics-in-the-tick):
/// a non-finite reading counts as a missing one, and neither panics nor stays in the estimate.
///
/// What it has never had a measurement for, it reports as NaN, not 0: the controllers fly
/// level on an unknown position, while a 0 reads as a measured one that never changes. Sent to
/// a waypoint 10 m off on such a 0, a sim copter was 489 m away 30 s later (#241).
pub trait Estimator {
    /// Advances by `dt` with the tick's readings and returns the state, in the
    /// [`VehicleState` frame contract](VehicleState#frame-contract).
    ///
    /// The first call, made once before the control loop starts, passes `Duration::ZERO`:
    /// start from `frame` without integrating.
    fn estimate(&mut self, dt: Duration, frame: &SensorFrame) -> VehicleState;

    /// Which parts of the last estimate can be trusted. Required, with no healthy default:
    /// failsafes and arming checks act on it.
    fn health(&self) -> EstimatorHealth;
}

/// Which parts of an estimate can be flown on. The default trusts nothing.
///
/// Separate flags because the sensors are: without a position source a copter still has a tilt,
/// heading, and height to hold, and can land on them.
///
/// # Examples
///
/// ```
/// use stable_flight::estimation::EstimatorHealth;
///
/// // IMU, barometer, and magnetometer working; nothing measures horizontal position.
/// let health = EstimatorHealth { tilt: true, heading: true, vertical: true, horizontal: false };
/// assert_ne!(health, EstimatorHealth::default());
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct EstimatorHealth {
    /// Roll, pitch, and the body rates: the least a vehicle needs to stay upright.
    pub tilt: bool,
    /// Heading.
    pub heading: bool,
    /// Altitude and climb rate.
    pub vertical: bool,
    /// Position and velocity, north and east.
    pub horizontal: bool,
}

/// A [`StateSource`] made of [`Sensors`] and an [`Estimator`]: each tick reads the sensors,
/// then fuses the readings.
///
/// The shape on hardware, beside an actuator in a [`ComposedVehicle`](crate::ComposedVehicle).
/// From a running [`FlightLoop`](crate::FlightLoop) the estimator's health is
/// `flight_loop.vehicle().source().estimator().health()`.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use stable_flight::estimation::{Estimator, EstimatorHealth, Fused, SensorFrame, Sensors};
/// use stable_flight::testing::NullVehicle;
/// use stable_flight::{ComposedVehicle, StateSource, Vec3, VehicleState};
///
/// struct Board;
/// impl Sensors for Board {
///     fn sample(&mut self, _dt: Duration) -> SensorFrame {
///         SensorFrame::default()
///     }
/// }
///
/// /// Reports the barometer's altitude, and nothing else.
/// struct AltitudeOnly {
///     altitude_m: f32,
/// }
/// impl Estimator for AltitudeOnly {
///     fn estimate(&mut self, _dt: Duration, frame: &SensorFrame) -> VehicleState {
///         if let Some(baro) = frame.baro {
///             self.altitude_m = baro.altitude_m;
///         }
///         VehicleState {
///             position_m: Vec3::new(f32::NAN, f32::NAN, self.altitude_m),
///             ..Default::default()
///         }
///     }
///     fn health(&self) -> EstimatorHealth {
///         EstimatorHealth { vertical: self.altitude_m.is_finite(), ..Default::default() }
///     }
/// }
///
/// let source = Fused::new(Board, AltitudeOnly { altitude_m: f32::NAN });
/// let mut vehicle = ComposedVehicle::new(source, NullVehicle::new());
/// vehicle.state(Duration::ZERO);
/// assert!(!vehicle.source().estimator().health().vertical); // no reading yet
/// ```
#[derive(Debug, Clone, Default)]
pub struct Fused<S, E> {
    sensors: S,
    estimator: E,
}

impl<S, E> Fused<S, E> {
    /// Feeds `sensors`' readings to `estimator`.
    pub fn new(sensors: S, estimator: E) -> Self {
        Fused { sensors, estimator }
    }

    /// The sensors.
    pub fn sensors(&self) -> &S {
        &self.sensors
    }

    /// The estimator.
    pub fn estimator(&self) -> &E {
        &self.estimator
    }

    /// Splits back into `(sensors, estimator)`.
    pub fn into_parts(self) -> (S, E) {
        (self.sensors, self.estimator)
    }
}

impl<S: Sensors, E: Estimator> StateSource for Fused<S, E> {
    fn state(&mut self, dt: Duration) -> VehicleState {
        let frame = self.sensors.sample(dt);
        self.estimator.estimate(dt, &frame)
    }
}
