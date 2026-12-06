//! What the sensors measured this tick: see [`SensorFrame`].

use core::time::Duration;

use crate::Vec3;

/// One tick's sensor readings. A field is `None` when its sensor has nothing new: a sensor
/// slower than the loop (a barometer at 50 Hz under a 250 Hz loop) reports on the ticks it
/// sampled, so an [`Estimator`](super::Estimator) never counts one reading twice.
///
/// # Frame contract
///
/// Readings are in SI units and the FRD body frame (`x` forward, `y` right, `z` down) of the
/// airframe, the one [`VehicleState`](crate::VehicleState#frame-contract) uses. [`Sensors`]
/// has already applied how the board is mounted and each sensor's calibration, so an estimator
/// works on any board.
///
/// | Reading | Level, at rest, nose north | Positive |
/// |---|---|---|
/// | [`gyro_radps`](ImuSample::gyro_radps) | `(0, 0, 0)` | roll right, nose up, nose right |
/// | [`specific_force_mps2`](ImuSample::specific_force_mps2) | `(0, 0, −g)` | pushed forward, right, down |
/// | [`altitude_m`](BaroSample::altitude_m) | the ground's altitude | up |
/// | [`field_ut`](MagSample::field_ut) | `(north, east, down)` parts of the Earth's field | forward, right, down |
///
/// # Examples
///
/// ```
/// use stable_flight::estimation::{ImuSample, SensorFrame};
/// use stable_flight::{GRAVITY, Vec3};
///
/// // A tick on which only the IMU had a reading: level and still.
/// let frame = SensorFrame {
///     imu: Some(ImuSample {
///         gyro_radps: Vec3::zeros(),
///         specific_force_mps2: Vec3::new(0.0, 0.0, -GRAVITY),
///     }),
///     ..Default::default()
/// };
/// assert!(frame.baro.is_none());
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SensorFrame {
    /// Gyro and accelerometer, normally new every tick.
    pub imu: Option<ImuSample>,
    /// Barometer.
    pub baro: Option<BaroSample>,
    /// Magnetometer.
    pub mag: Option<MagSample>,
}

/// The gyro and accelerometer, each averaged over the tick.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ImuSample {
    /// Body rates about forward, right, and down, in rad/s, with the gyro's bias still in
    /// them: the [`Estimator`](super::Estimator) estimates and removes it.
    pub gyro_radps: Vec3,
    /// What the accelerometer feels along forward, right, and down, in m/s²: the vehicle's
    /// acceleration less gravity. Resting on the ground it feels the ground pushing up, which
    /// is `−g` along down.
    pub specific_force_mps2: Vec3,
}

/// The barometer's altitude.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BaroSample {
    /// Altitude above the driver's datum (e.g. where it booted), in m, up positive. The driver
    /// converts from pressure.
    pub altitude_m: f32,
}

/// The magnetometer's field.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MagSample {
    /// The Earth's magnetic field along forward, right, and down, in µT, with the vehicle's own
    /// field calibrated out.
    pub field_ut: Vec3,
}

/// Most body rate, in rad/s, and specific force, in m/s², a reading may hold and be used: far
/// past any sensor's range (a 2000°/s gyro reads 35 rad/s, a 32 g accelerometer 314 m/s²), and
/// small enough that nothing computed from it overflows.
const MAX_IMU_READING: f32 = 1e4;

impl ImuSample {
    /// Whether every component is finite and physically possible. NaN fails the comparison.
    pub(crate) fn is_usable(&self) -> bool {
        self.gyro_radps
            .iter()
            .chain(&self.specific_force_mps2)
            .all(|reading| reading.abs() <= MAX_IMU_READING)
    }
}

/// Furthest from the datum, in m, a barometer reading may be and be used: above any altitude a
/// barometer works at, and small enough that nothing computed from it overflows.
const MAX_BARO_ALTITUDE_M: f32 = 1e5;

/// Strongest field, in µT, a magnetometer reading may hold and be used: the Earth's is under
/// 70 µT, a magnetometer saturates in the thousands, and a sum of readings this size can't
/// overflow.
const MAX_FIELD_UT: f32 = 1e4;

impl MagSample {
    /// Whether every component is finite and physically possible. NaN fails the comparison.
    pub(crate) fn is_usable(&self) -> bool {
        self.field_ut.iter().all(|ut| ut.abs() <= MAX_FIELD_UT)
    }
}

impl BaroSample {
    /// Whether the altitude is finite and physically possible. NaN fails the comparison.
    pub(crate) fn is_usable(&self) -> bool {
        self.altitude_m.abs() <= MAX_BARO_ALTITUDE_M
    }
}

/// Reads the sensors: a board's drivers, or readings synthesized from a simulator's true state.
///
/// # Examples
///
/// ```
/// use std::time::Duration;
/// use stable_flight::Vec3;
/// use stable_flight::estimation::{BaroSample, ImuSample, SensorFrame, Sensors};
///
/// /// An IMU read every tick and a barometer read every fifth.
/// struct Board {
///     ticks: u32,
/// }
///
/// impl Sensors for Board {
///     fn sample(&mut self, _dt: Duration) -> SensorFrame {
///         let baro_due = self.ticks % 5 == 0;
///         self.ticks += 1;
///         SensorFrame {
///             imu: Some(ImuSample::default()),
///             baro: baro_due.then_some(BaroSample { altitude_m: 12.0 }),
///             mag: None,
///         }
///     }
/// }
///
/// let mut board = Board { ticks: 0 };
/// assert!(board.sample(Duration::ZERO).baro.is_some());
/// assert!(board.sample(Duration::from_millis(4)).baro.is_none());
/// ```
pub trait Sensors {
    /// The readings new since the last call, in the
    /// [`SensorFrame` frame contract](SensorFrame#frame-contract).
    ///
    /// `dt` is the time since that call; the first, made once before the control loop starts,
    /// passes `Duration::ZERO` (as [`StateSource::state`](crate::StateSource::state) does).
    /// Called once a tick, it must not block for longer than one.
    fn sample(&mut self, dt: Duration) -> SensorFrame;
}
