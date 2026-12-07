//! Arming and landing on what the estimator trusts: see [`EstimatorFailsafe`].
//!
//! An estimator says which parts of its estimate can be flown on ([`EstimatorHealth`]). Before
//! arming, that decides whether the vehicle may arm; in flight, losing the position a waypoint
//! needs lands it, as ArduPilot's EKF failsafe does (`Copter::ekf_check`, `FS_EKF_ACTION` 1).

use crate::commanders::{TouchdownConfig, TouchdownDetector};
use crate::controllers::{InvalidConfig, check_limit};
use crate::estimation::EstimatorHealth;
use crate::{
    Command, Commander, ControlInput, ControlMode, FailsafeState, LandCommand, Vec2, VehicleState,
};

#[cfg(test)]
mod tests;

/// Default [`EstimatorFailsafeConfig::lost_for_s`]: ArduPilot's `Copter::ekf_check` needs 1 s
/// of bad estimates (10 checks at 10 Hz) before its failsafe.
pub const DEFAULT_LOST_FOR_S: f32 = 1.0;

/// What an [`EstimatorFailsafe`] needs from the estimate, and how long a loss must last.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EstimatorFailsafeConfig {
    /// The parts of the estimate that must be trusted before the vehicle arms: each one set
    /// here must be set in the health. Defaults to tilt, heading, and height (`vertical`), what
    /// a copter holds without a position.
    pub arm_requires: EstimatorHealth,
    /// How long, in s, a part the flight needs must stay untrusted before the vehicle lands, so
    /// a moment's loss doesn't. Must be non-negative and finite. Defaults to
    /// [`DEFAULT_LOST_FOR_S`].
    pub lost_for_s: f32,
    /// When the land has touched down, and the vehicle disarms.
    pub touchdown: TouchdownConfig,
}

impl Default for EstimatorFailsafeConfig {
    fn default() -> Self {
        Self {
            arm_requires: EstimatorHealth {
                tilt: true,
                heading: true,
                vertical: true,
                horizontal: false,
            },
            lost_for_s: DEFAULT_LOST_FOR_S,
            touchdown: TouchdownConfig::default(),
        }
    }
}

impl EstimatorFailsafeConfig {
    /// Checks the documented requirements of every field, and the touchdown config
    /// ([`TouchdownConfig::validate`], section `touchdown`).
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] naming the first field out of range.
    pub fn validate(&self) -> Result<(), InvalidConfig> {
        check_limit("lost_for_s", self.lost_for_s)?;
        self.touchdown
            .validate()
            .map_err(|e| e.in_section("touchdown"))
    }
}

/// Flies `inner`, arming only on a trusted estimate and landing when a waypoint loses the
/// position it flies to.
///
/// The application hands it the estimator's health before each tick
/// ([`set_health`](Self::set_health)), from
/// [`Estimator::health`](crate::estimation::Estimator::health).
///
/// - **Arming** needs every part of the estimate in
///   [`arm_requires`](EstimatorFailsafeConfig::arm_requires) trusted. An arm request before then
///   is refused, as ArduPilot's and PX4's arming checks refuse one: the vehicle stays disarmed
///   until the request drops and comes back, rather than arming on its own once the estimator
///   aligns, after a ground station was told the arm failed. Once armed, the vehicle stays
///   armed whatever the health, until the inner commander disarms it or a land touches down.
/// - **In flight**, a part the flight needs that stays untrusted for
///   [`lost_for_s`](EstimatorFailsafeConfig::lost_for_s) is reacted to:
///
///   | Untrusted | Reaction |
///   |---|---|
///   | `horizontal` (position), flying a [`ControlInput::Waypoint`] or [`ControlInput::Land`] to a position | land, without a position |
///   | `vertical` (height and climb rate) | none yet: a land flies the height it lost |
///   | `tilt` | none: a land can't fly without one either |
///   | `heading` | none: a copter holds its height and level without one |
///
///   ArduPilot's EKF failsafe lands the same way (`FS_EKF_ACTION` 1); PX4 descends or
///   terminates (`Failsafe::checkModeFallback`). Neither disarms a flying vehicle on a bad
///   estimate, and neither does this.
/// - **The land** runs until it touches down, whatever the health does meanwhile, as ArduPilot's
///   does, unless the pilot takes over: an input that needs no position (attitude, an altitude
///   hold, a waypoint or a land at no position) ends it, as ArduPilot's `Copter::set_mode` still
///   enters a mode that needs no position after its EKF failsafe. Only the pilot's input does:
///   while the inner commander reports its fallback flying ([`FailsafeState::Fallback`] or
///   [`AwaitingSticks`](FailsafeState::AwaitingSticks)), a hold without a position lands on. A
///   disarm from the inner commander is honored at any time. On touchdown the vehicle disarms,
///   and stays disarmed until the inner commander's arm request drops and comes back.
///
/// An inner commander that latches its arm request (a link's) only drops it on the next disarm
/// request: while [`holds_disarmed`](Self::holds_disarmed), the application syncs it to
/// disarmed, so the next arm request counts.
///
/// The inner commander runs every tick, flying or not, and its
/// [`failsafe`](Commander::failsafe) state passes through: that reports the link, and
/// [`is_landing`](Self::is_landing) this land.
///
/// # Examples
///
/// ```
/// use stable_flight::commanders::{EstimatorFailsafe, EstimatorFailsafeConfig};
/// use stable_flight::estimation::EstimatorHealth;
/// use stable_flight::{Command, Commander, ControlInput, VehicleState};
///
/// struct ArmSwitch(bool);
/// impl Commander for ArmSwitch {
///     fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
///         Command::new(self.0, ControlInput::AltitudeHold(Default::default()))
///     }
/// }
///
/// let mut commander = EstimatorFailsafe::new(ArmSwitch(true), EstimatorFailsafeConfig::default())?;
/// let state = VehicleState::default();
/// commander.set_health(EstimatorHealth::default()); // aligning
/// assert!(!commander.next_command(0.004, &state).arm);
/// assert!(commander.holds_disarmed());
///
/// let trusted = EstimatorHealth { tilt: true, heading: true, vertical: true, horizontal: false };
/// commander.set_health(trusted);
/// assert!(!commander.next_command(0.004, &state).arm, "refused until asked again");
///
/// commander.inner_mut().0 = false;
/// commander.next_command(0.004, &state);
/// commander.inner_mut().0 = true;
/// assert!(commander.next_command(0.004, &state).arm);
/// # Ok::<(), stable_flight::controllers::InvalidConfig>(())
/// ```
#[derive(Debug)]
pub struct EstimatorFailsafe<C> {
    inner: C,
    config: EstimatorFailsafeConfig,
    health: EstimatorHealth,
    /// How long a part the flight needs has been untrusted, in s.
    lost_s: f32,
    /// The land it flies, from where the vehicle was when it started.
    land: Option<LandCommand>,
    /// Holds the vehicle disarmed after a refused arm request or a touchdown, until the inner
    /// commander's arm request drops.
    held_disarmed: bool,
    /// The last command flown.
    last: Command,
    touchdown: TouchdownDetector,
}

impl<C: Commander> EstimatorFailsafe<C> {
    /// Flies `inner`, gated on the estimate per `config`. Trusts nothing until the first
    /// [`set_health`](Self::set_health).
    ///
    /// # Errors
    ///
    /// [`InvalidConfig`] if `config` fails [`EstimatorFailsafeConfig::validate`].
    pub fn new(inner: C, config: EstimatorFailsafeConfig) -> Result<Self, InvalidConfig> {
        config.validate()?;
        let touchdown = TouchdownDetector::new(config.touchdown)?;
        Ok(Self {
            inner,
            config,
            health: EstimatorHealth::default(),
            lost_s: 0.0,
            land: None,
            held_disarmed: false,
            last: Command::default(),
            touchdown,
        })
    }

    /// Sets what the estimate can be trusted for, as of the coming tick.
    pub fn set_health(&mut self, health: EstimatorHealth) {
        self.health = health;
    }

    /// The inner commander.
    pub fn inner(&self) -> &C {
        &self.inner
    }

    /// The inner commander, to change between ticks.
    pub fn inner_mut(&mut self) -> &mut C {
        &mut self.inner
    }

    /// Whether the vehicle is held disarmed until the inner commander's arm request drops: after
    /// an arm request the estimate couldn't support, or a touchdown.
    pub fn holds_disarmed(&self) -> bool {
        self.held_disarmed
    }

    /// Whether the vehicle is landing on a lost estimate.
    pub fn is_landing(&self) -> bool {
        self.land.is_some()
    }

    /// Whether the health holds every part `required` names.
    fn trusts(&self, required: &EstimatorHealth) -> bool {
        let health = &self.health;
        (!required.tilt || health.tilt)
            && (!required.heading || health.heading)
            && (!required.vertical || health.vertical)
            && (!required.horizontal || health.horizontal)
    }

    /// Whether flying `input` needs a part of the estimate that isn't trusted.
    fn needs_what_is_lost(&self, input: &ControlInput) -> bool {
        // TODO(#736): a lost height descends on thrust; a land would fly the height it lost.
        needs_position(input) && !self.health.horizontal
    }

    /// Whether the inner commander's input is the pilot's: no fallback of its own flies.
    fn pilot_flies(&self) -> bool {
        matches!(self.inner.failsafe(), None | Some(FailsafeState::Primary))
    }

    /// `command`, with the arm gate and the land applied, before touchdown.
    fn gate(&mut self, dt: f32, command: Command) -> Command {
        if !command.arm {
            // A disarm from the inner commander is honored at once, and ends any land.
            self.held_disarmed = false;
            self.land = None;
            self.lost_s = 0.0;
            return command;
        }
        if !self.last.arm && !self.trusts(&self.config.arm_requires) {
            // Refused, and not acted on once the estimate is trusted.
            self.held_disarmed = true;
        }
        if self.held_disarmed {
            return Command {
                arm: false,
                ..command
            };
        }
        if self.land.is_some() && self.pilot_flies() && !needs_position(&command.input) {
            // The pilot took over in a mode the estimate can fly.
            self.land = None;
        }
        if self.land.is_none() && self.last.arm {
            self.lost_s = if self.needs_what_is_lost(&command.input) {
                self.lost_s + dt
            } else {
                0.0
            };
            if self.lost_s >= self.config.lost_for_s {
                // The position is what was lost.
                self.land = Some(LandCommand {
                    position_m: Vec2::repeat(f32::NAN),
                });
            }
        }
        match self.land {
            Some(land) => Command {
                input: ControlInput::Land(land),
                ..command
            },
            None => command,
        }
    }

    /// `command`, disarmed once the land it flies touches down.
    fn disarm_on_touchdown(&mut self, dt: f32, state: &VehicleState, command: Command) -> Command {
        if self.land.is_none() || !command.arm || command.input.mode() != ControlMode::Land {
            self.touchdown.reset();
            return command;
        }
        if !self.touchdown.update(dt, state.velocity_mps.z) {
            return command;
        }
        self.land = None;
        self.lost_s = 0.0;
        self.held_disarmed = true;
        Command {
            arm: false,
            ..command
        }
    }
}

impl<C: Commander> Commander for EstimatorFailsafe<C> {
    fn next_command(&mut self, dt: f32, current_state: &VehicleState) -> Command {
        let command = self.inner.next_command(dt, current_state);
        let command = self.gate(dt, command);
        let command = self.disarm_on_touchdown(dt, current_state, command);
        self.last = command;
        command
    }

    fn failsafe(&self) -> Option<FailsafeState> {
        self.inner.failsafe()
    }
}

/// Whether flying `input` needs a horizontal position: a waypoint or a land at one. At a NaN
/// position, a waypoint holds the altitude, level, and a land descends level: neither needs one.
fn needs_position(input: &ControlInput) -> bool {
    let position_m = match input {
        ControlInput::Waypoint(waypoint) => waypoint.position_m,
        ControlInput::Land(land) => land.position_m,
        _ => return false,
    };
    position_m.iter().any(|m| m.is_finite())
}
