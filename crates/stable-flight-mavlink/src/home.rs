//! Where home is: see [`HomeTracker`].

use stable_flight::{Vec2, Vec3};

#[cfg(test)]
mod tests;

/// Tracks home, the local position `HOME_POSITION` reports and relative altitude is measured
/// from: the position at the latest arming (the takeoff point), or before the first arm, the
/// first finite one.
///
/// Its altitude and its horizontal position latch apart, since an estimator may know only the
/// altitude. One that isn't finite at arming keeps its last value, and latches at its next finite
/// one while still armed. So a horizontal position found in flight sets home there, at the
/// altitude of the arming, and relative altitude doesn't jump.
///
/// # Examples
///
/// ```
/// use stable_flight_mavlink::HomeTracker;
///
/// let mut home = HomeTracker::default();
/// assert!(home.update(false, [0.0, 0.0, 5.0].into())); // first finite position
/// assert!(!home.update(false, [1.0, 0.0, 5.0].into())); // moved while disarmed: home stays
/// assert!(home.update(true, [1.0, 0.0, 5.0].into())); // arming re-latches
/// assert_eq!(home.home_m(), Some([1.0, 0.0, 5.0].into()));
///
/// let mut home = HomeTracker::default();
/// assert!(home.update(true, [f32::NAN, f32::NAN, 5.0].into())); // no horizontal position
/// assert_eq!((home.home_altitude_m(), home.home_m()), (Some(5.0), None));
/// ```
#[derive(Debug, Default)]
pub struct HomeTracker {
    /// North, east.
    position_m: Latch<Vec2>,
    altitude_m: Latch<f32>,
    /// The previous update's arm state, to find the arming edge.
    was_armed: bool,
}

impl HomeTracker {
    /// Advances by one update with the arm state and local `position_m` (north/east/up).
    /// Returns whether this update latched (set or moved) home's altitude or horizontal position.
    pub fn update(&mut self, armed: bool, position_m: Vec3) -> bool {
        let arming = armed && !self.was_armed;
        self.was_armed = armed;
        let horizontal_m = position_m.xy();
        let horizontal_finite = horizontal_m.iter().all(|c| c.is_finite());
        let altitude_m = position_m.z;
        // `|`, not `||`: both advance on every update.
        self.position_m
            .update(arming, armed, horizontal_finite.then_some(horizontal_m))
            | self
                .altitude_m
                .update(arming, armed, altitude_m.is_finite().then_some(altitude_m))
    }

    /// Home as local north/east/up, once a finite horizontal position and altitude have been
    /// seen.
    pub fn home_m(&self) -> Option<Vec3> {
        let position_m = self.position_m.value?;
        Some(Vec3::new(
            position_m.x,
            position_m.y,
            self.altitude_m.value?,
        ))
    }

    /// Home's altitude (local up), once a finite one has been seen, horizontal position or not.
    pub fn home_altitude_m(&self) -> Option<f32> {
        self.altitude_m.value
    }
}

/// One part of home.
#[derive(Debug, Default)]
struct Latch<T> {
    value: Option<T>,
    /// Armed since the last known value: latch the next one.
    pending: bool,
}

impl<T> Latch<T> {
    /// Takes `current` (`None` when unknown) at the arming, the first time it is known, or the
    /// first time since an arming without it. Returns whether it did.
    fn update(&mut self, arming: bool, armed: bool, current: Option<T>) -> bool {
        self.pending = arming || (self.pending && armed);
        if current.is_none() || !(self.pending || self.value.is_none()) {
            return false;
        }
        self.value = current;
        self.pending = false;
        true
    }
}
