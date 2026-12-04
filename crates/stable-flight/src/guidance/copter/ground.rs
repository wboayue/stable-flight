//! Whether a copter sits on the ground: read on entering a flight from how it was flying and its
//! height, and in flight from the ground holding it up against a target well below it. Its
//! settings: [`GroundConfig`].

use crate::VehicleState;
use crate::commanders::TouchdownConfig;
use crate::controllers::{AltitudeController, InvalidConfig, check_unit_interval};

use super::CopterGuidance;

#[cfg(test)]
mod tests;

/// Default [`GroundConfig::grounded_target_share`]. At a quarter, a full-down push on a
/// vehicle resting on the ground idles it in 1.45 s on the sim, against 1.63 s at a half; the
/// RealFlight QuadCopterX's pilot let go after about 1.4 s (#441).
pub const DEFAULT_GROUNDED_TARGET_SHARE: f32 = 0.25;

/// When a vehicle held up by the ground reads as on it.
///
/// # Examples
///
/// ```
/// use stable_flight::guidance::copter::GroundConfig;
///
/// let config = GroundConfig::default();
/// assert_eq!(config.touchdown.hold_s, 1.0);
/// assert!(config.validate().is_ok());
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundConfig {
    /// How long a vehicle must hold still against a target below it to read as on the ground,
    /// and the vertical speed that counts as still: the touchdown detector's settings. Defaults
    /// to [`TouchdownConfig::default`].
    pub touchdown: TouchdownConfig,
    /// How far below the vehicle its target must be, as a share of
    /// [`altitude_leash_m`](super::CopterGuidanceConfig::altitude_leash_m), for a vehicle held
    /// still to read as on the ground: a target that far below and a vehicle not following it
    /// means something holds it up. In the air the vehicle keeps up with a sinking target to
    /// within its tracking error, centimeters on the sim. Higher: a slow push on the ground
    /// idles later; lower: a lagging sink reads as grounded sooner. In `(0, 1]`. Defaults to
    /// [`DEFAULT_GROUNDED_TARGET_SHARE`].
    pub grounded_target_share: f32,
}

impl Default for GroundConfig {
    /// The touchdown detector's defaults and a quarter of the leash.
    fn default() -> Self {
        Self {
            touchdown: TouchdownConfig::default(),
            grounded_target_share: DEFAULT_GROUNDED_TARGET_SHARE,
        }
    }
}

impl GroundConfig {
    /// Checks that `touchdown` is valid ([`TouchdownConfig::validate`]) and
    /// `grounded_target_share` is in `(0, 1]`.
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        self.touchdown.validate()?;
        check_unit_interval("grounded_target_share", self.grounded_target_share)
    }
}

/// Whether the vehicle is on the ground, and what reads it.
#[derive(Debug, Clone)]
pub(super) struct GroundState {
    /// The last setpoint of any flight idled, or guidance was just primed: altitude-hold flight
    /// entered low starts on the ground. Kept across [`reset`](Self::reset).
    last_idle: bool,
    /// `None` until altitude-hold flight starts, which reads it from the height above the
    /// ground the guidance was primed on.
    landed: Option<bool>,
    /// How long, in s, the vehicle has held still against a stick down, its target well below
    /// it: the ground holding it up.
    grounded_s: f32,
}

impl Default for GroundState {
    /// Primed: on the ground.
    fn default() -> Self {
        Self {
            last_idle: true,
            landed: None,
            grounded_s: 0.0,
        }
    }
}

impl GroundState {
    /// Forgets whether the vehicle is landed, for when altitude-hold flight ends; the last
    /// setpoint's idle stays.
    pub(super) fn reset(&mut self) {
        *self = Self {
            last_idle: self.last_idle,
            ..Self::default()
        };
    }

    /// Notes whether this tick's setpoint, of any flight, idled.
    pub(super) fn note_idle(&mut self, idle: bool) {
        self.last_idle = idle;
    }
}

impl CopterGuidance {
    /// Updates whether the vehicle is on the ground and returns whether it sits there this
    /// tick, idling: landed (on entry, from its height; in flight, once the ground holds it up
    /// against a stick down) and the stick at or below the deadzone. A climb takes off, the
    /// altitude target then latching from the vehicle. Landing in flight clears the altitude
    /// target, its rate, and the altitude loop.
    ///
    /// The ground holds it up when, for [`touchdown`](GroundConfig::touchdown)'s
    /// `hold_s`, it stays slower than its `stopped_mps` while its target is at least
    /// [`grounded_target_share`](GroundConfig::grounded_target_share) of the leash below
    /// it. It needs no descent first, so a stick pushed down on a vehicle already resting on
    /// the ground idles it: released less than a second after a touchdown, the RealFlight
    /// QuadCopterX locked its height there and sat at hover thrust, and a later push couldn't
    /// idle it (#441). The target condition keeps a slow sink in the air, which the vehicle
    /// follows, from reading as a touchdown.
    ///
    /// It also stands in for the low-thrust check of ArduPilot's and PX4's land detectors
    /// (`Copter::update_land_detector`'s motors at their lower limit,
    /// `MulticopterLandDetector::_get_ground_contact_state`'s thrust under a share of hover):
    /// with the target that far below, the altitude loop pulls the thrust well under hover, so
    /// a vehicle that still doesn't sink is held up by something else. At the defaults, a
    /// resting vehicle's thrust falls to 0.27 of a 0.5 hover once the target reaches the leash;
    /// a thrust share like PX4's 0.3 would never idle it, since the leash caps the pull.
    pub(super) fn update_ground(
        &mut self,
        dt: f32,
        rate_mps: f32,
        estimated_state: &VehicleState,
    ) -> bool {
        let airborne_height_m = self.config.airborne_height_m;
        // Entering on the ground means idling there: the last setpoint idled (or guidance was
        // just primed, as at arming) within `airborne_height_m` of the ground. A hover that
        // low isn't landed: its last setpoint flew.
        let landed_on_entry =
            self.ground.last_idle && self.wind.on_ground(airborne_height_m, estimated_state);
        let landed = *self.ground.landed.get_or_insert(landed_on_entry);
        if landed {
            if rate_mps <= 0.0 {
                return true;
            }
            self.ground.landed = Some(false);
            self.ground.grounded_s = 0.0;
            return false;
        }
        if rate_mps >= 0.0 {
            self.ground.grounded_s = 0.0;
            return false;
        }
        let config = &self.config.ground;
        let altitude_m = estimated_state.position_m.z;
        let below_m = self.config.altitude_leash_m * config.grounded_target_share;
        let target_below = self
            .altitude_target_m
            .is_some_and(|target_m| target_m <= altitude_m - below_m);
        // `<` is false for a NaN speed: an unknown speed never reads as held still.
        let still = estimated_state.velocity_mps.z.abs() < config.touchdown.stopped_mps;
        self.ground.grounded_s = if still && target_below {
            self.ground.grounded_s + dt
        } else {
            0.0
        };
        if self.ground.grounded_s < config.touchdown.hold_s {
            return false;
        }
        // Down: the next climb starts from the vehicle, not from a target leashed below it,
        // and carries none of the integral the ground pushed against.
        self.ground.landed = Some(true);
        self.altitude_target_m = None;
        self.descent_speed_mps = 0.0;
        self.altitude = AltitudeController::default();
        true
    }
}
