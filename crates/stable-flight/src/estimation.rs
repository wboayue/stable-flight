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
//! [`wind`] estimates the wind from the state.

mod fused;
mod sensors;
pub mod wind;

pub use fused::{Estimator, EstimatorHealth, Fused};
pub use sensors::{BaroSample, ImuSample, MagSample, SensorFrame, Sensors};
