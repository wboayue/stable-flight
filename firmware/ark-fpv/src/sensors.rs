//! The board's sensors as the flight loop's [`Sensors`].

use core::hint::black_box;
use core::time::Duration;

use heapless::spsc::Consumer;
use stable_flight::Vec3;
use stable_flight::estimation::{BaroSample, ImuSample, MagSample, SensorFrame, Sensors};

/// Tick samples queued from the IMU's interrupt; holds one fewer than this.
pub const IMU_QUEUE: usize = 3;

/// The IMU's tick samples from its interrupt, with the barometer and magnetometer held level
/// and pointing north until their drivers land: TODO(#131), TODO(#132). The held readings pass
/// through `black_box`, so the optimizer can't fold the estimator's updates on them away.
pub struct BoardSensors {
    imu: Consumer<'static, ImuSample, IMU_QUEUE>,
}

impl BoardSensors {
    pub fn new(imu: Consumer<'static, ImuSample, IMU_QUEUE>) -> Self {
        Self { imu }
    }
}

impl Sensors for BoardSensors {
    /// The newest IMU sample, or none if none arrived since the last tick (the estimator
    /// counts the gap). An older one still queued (a tick ran late) is dropped.
    fn sample(&mut self, _dt: Duration) -> SensorFrame {
        let mut imu = None;
        while let Some(sample) = self.imu.dequeue() {
            imu = Some(sample);
        }
        SensorFrame {
            imu,
            baro: Some(black_box(BaroSample { altitude_m: 0.0 })),
            mag: Some(black_box(MagSample {
                field_ut: Vec3::new(20.0, 0.0, 45.0),
            })),
            // TODO(#129): the receiver's driver. Behind `black_box` so the estimator's GNSS
            // paths stay linked and the flash cost is the real one.
            gnss: black_box(None),
        }
    }
}
