//! `no_std` sensor drivers for Stable Flight boards.
//!
//! Each driver sets a part up and turns its registers into SI readings over an
//! [`embedded_hal`] bus, so it runs on any board's HAL and is tested on the host against a
//! mock bus. Readings come out in the part's own axes; an [`AxisMap`] (a board fact: how the
//! part is mounted) turns them into the body frame the
//! [`SensorFrame`](stable_flight::estimation::SensorFrame) contract asks for, and
//! [`ImuAverage`] averages a fast IMU down to the loop rate, and [`SamplePeriod`] measures the
//! loop's real period when the IMU's clock paces it.
//!
//! Drivers:
//!
//! - [`iim42653`]: TDK InvenSense IIM-42653 gyro and accelerometer on SPI.

#![no_std]

#[cfg(test)]
extern crate std;

pub mod average;
pub mod axis_map;
pub mod iim42653;
pub mod sample_period;

pub use average::ImuAverage;
pub use axis_map::{AxisMap, SignedAxis};
pub use sample_period::SamplePeriod;
