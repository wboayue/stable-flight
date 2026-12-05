//! From sensor readings to the vehicle state, and estimates built beyond it.
//!
//! On hardware the state is worked out from sensors in two steps, each behind a trait:
//!
//! - [`Sensors`] reads the hardware (or a simulator's synthesized readings) into a
//!   [`SensorFrame`];
//! - an [`Estimator`] fuses each frame into a [`VehicleState`](crate::VehicleState) and says
//!   which parts of it can be trusted ([`EstimatorHealth`]).
//!
//! [`Fused`] joins the two into the [`StateSource`](crate::StateSource) the flight loop reads,
//! so neither the loop nor a simulator backend that reports the true state knows about sensors.
//!
//! [`complementary`] is the reference estimator: attitude and height from an IMU, a
//! magnetometer, and a barometer.
//!
//! [`synthetic`] makes up the readings from a simulator's true state, so an estimator flies
//! there too.
//!
//! [`wind`] estimates the wind from the state.

pub mod complementary;
mod fused;
#[cfg(feature = "fusion-nav")]
pub mod fusion_nav;
mod sensors;
pub mod synthetic;
#[cfg(test)]
mod test_support;
pub mod wind;

pub use fused::{Estimator, EstimatorHealth, Fused};
pub use sensors::{BaroSample, ImuSample, MagSample, SensorFrame, Sensors};
