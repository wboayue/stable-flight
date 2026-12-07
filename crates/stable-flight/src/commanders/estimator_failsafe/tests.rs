use std::cell::Cell;
use std::rc::Rc;

use assert2::{assert, check};

use super::*;
use crate::{AltitudeHoldCommand, AttitudeCommand, Vec3, WaypointCommand};

const DT: f32 = 0.1;

/// Ticks the default 1 s loss takes, clear of rounding.
const LOST_TICKS: usize = 11;

const TRUSTED: EstimatorHealth = EstimatorHealth {
    tilt: true,
    heading: true,
    vertical: true,
    horizontal: true,
};

/// What the scripted inner commander asks for, shared with the test.
#[derive(Debug)]
struct Script {
    arm: Cell<bool>,
    input: Cell<ControlInput>,
    /// Who flies the inner commander, as its `failsafe` reports.
    flying: Cell<Option<FailsafeState>>,
    ticks: Cell<u32>,
}

struct Scripted(Rc<Script>);

impl Commander for Scripted {
    fn next_command(&mut self, _dt: f32, _state: &VehicleState) -> Command {
        self.0.ticks.set(self.0.ticks.get() + 1);
        Command::new(self.0.arm.get(), self.0.input.get())
    }

    fn failsafe(&self) -> Option<FailsafeState> {
        self.0.flying.get()
    }
}

fn hover() -> ControlInput {
    ControlInput::AltitudeHold(AltitudeHoldCommand::default())
}

fn waypoint() -> ControlInput {
    ControlInput::Waypoint(WaypointCommand::default())
}

/// A waypoint at no position: hold the altitude, level.
fn hold_altitude() -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        position_m: Vec2::repeat(f32::NAN),
        ..Default::default()
    })
}

/// A land at (3, 4).
fn land_at_a_position() -> ControlInput {
    ControlInput::Land(LandCommand {
        position_m: Vec2::new(3.0, 4.0),
    })
}

/// A land where the vehicle is, level.
fn land_level() -> ControlInput {
    ControlInput::Land(LandCommand {
        position_m: Vec2::repeat(f32::NAN),
    })
}

/// A failsafe over a commander asking to arm and fly `input`, and the script to change it.
fn failsafe_over(input: ControlInput) -> (EstimatorFailsafe<Scripted>, Rc<Script>) {
    let script = Rc::new(Script {
        arm: Cell::new(true),
        input: Cell::new(input),
        flying: Cell::new(Some(FailsafeState::Primary)),
        ticks: Cell::new(0),
    });
    let failsafe = EstimatorFailsafe::new(
        Scripted(Rc::clone(&script)),
        EstimatorFailsafeConfig::default(),
    )
    .expect("valid config");
    (failsafe, script)
}

/// A vehicle at 10 m over (3, 4), still.
fn hovering() -> VehicleState {
    VehicleState {
        position_m: Vec3::new(3.0, 4.0, 10.0),
        ..Default::default()
    }
}

/// Runs `ticks` ticks on `health` in `state`, returning the last command.
fn run(
    failsafe: &mut EstimatorFailsafe<Scripted>,
    health: EstimatorHealth,
    state: &VehicleState,
    ticks: usize,
) -> Command {
    failsafe.set_health(health);
    let mut command = Command::default();
    for _ in 0..ticks {
        command = failsafe.next_command(DT, state);
    }
    command
}

/// `TRUSTED` with the part `lose` clears untrusted.
fn losing(lose: fn(&mut EstimatorHealth)) -> EstimatorHealth {
    let mut health = TRUSTED;
    lose(&mut health);
    health
}

#[test]
fn arms_only_on_what_arming_requires() {
    let no_position = losing(|h| h.horizontal = false);
    // (what, health, arms)
    let rows = [
        ("nothing trusted", EstimatorHealth::default(), false),
        (
            "no tilt",
            losing(|h| (h.tilt, h.horizontal) = (false, false)),
            false,
        ),
        (
            "no heading",
            losing(|h| (h.heading, h.horizontal) = (false, false)),
            false,
        ),
        (
            "no height",
            losing(|h| (h.vertical, h.horizontal) = (false, false)),
            false,
        ),
        ("no position", no_position, true),
        ("everything", TRUSTED, true),
    ];
    for (what, health, arms) in rows {
        let (mut failsafe, _) = failsafe_over(hover());
        check!(
            run(&mut failsafe, health, &hovering(), 1).arm == arms,
            "{what}"
        );
    }
}

#[test]
fn an_arm_request_before_the_estimate_is_trusted_is_refused_until_asked_again() {
    let (mut failsafe, script) = failsafe_over(waypoint());
    check!(!run(&mut failsafe, EstimatorHealth::default(), &hovering(), 20).arm);
    check!(
        script.ticks.get() == 20,
        "the inner commander runs while held"
    );
    check!(failsafe.holds_disarmed());
    check!(
        !run(&mut failsafe, TRUSTED, &hovering(), 5).arm,
        "trusted, but the request came before"
    );
    script.arm.set(false);
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    check!(!failsafe.holds_disarmed());
    script.arm.set(true);
    check!(run(&mut failsafe, TRUSTED, &hovering(), 1).arm);
    // Untrusted again: still armed, landing rather than disarming.
    check!(run(&mut failsafe, EstimatorHealth::default(), &hovering(), 20).arm);
    check!(failsafe.is_landing());
}

#[test]
fn lands_once_a_waypoint_has_lost_its_position() {
    let without_a_position = land_level();
    // (what, input, health, what it flies after the loss)
    let rows = [
        ("height", hover(), losing(|h| h.vertical = false), hover()),
        (
            "height, on a waypoint",
            waypoint(),
            losing(|h| h.vertical = false),
            waypoint(),
        ),
        (
            "position, on a waypoint",
            waypoint(),
            losing(|h| h.horizontal = false),
            without_a_position,
        ),
        (
            "position, on a land at one",
            land_at_a_position(),
            losing(|h| h.horizontal = false),
            without_a_position,
        ),
        (
            "position, holding altitude",
            hover(),
            losing(|h| h.horizontal = false),
            hover(),
        ),
        (
            "position, on a waypoint without one",
            hold_altitude(),
            losing(|h| h.horizontal = false),
            hold_altitude(),
        ),
        ("tilt", hover(), losing(|h| h.tilt = false), hover()),
        (
            "heading",
            waypoint(),
            losing(|h| h.heading = false),
            waypoint(),
        ),
    ];
    for (what, input, health, expected) in rows {
        let (mut failsafe, _) = failsafe_over(input);
        run(&mut failsafe, TRUSTED, &hovering(), 1);
        let command = run(&mut failsafe, health, &hovering(), LOST_TICKS - 2);
        check!(
            format!("{:?}", command.input) == format!("{input:?}"),
            "{what}: before the loss has lasted"
        );
        let command = run(&mut failsafe, health, &hovering(), 2);
        check!(command.arm, "{what}");
        check!(
            format!("{:?}", command.input) == format!("{expected:?}"),
            "{what}"
        );
        let lands = format!("{expected:?}") != format!("{input:?}");
        check!(failsafe.is_landing() == lands, "{what}");
    }
}

#[test]
fn a_loss_shorter_than_the_limit_lands_nothing() {
    let (mut failsafe, _) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    let no_position = losing(|h| h.horizontal = false);
    for _ in 0..3 {
        run(&mut failsafe, no_position, &hovering(), LOST_TICKS - 3);
        run(&mut failsafe, TRUSTED, &hovering(), 1);
    }
    check!(!failsafe.is_landing());
}

#[test]
fn the_land_runs_to_touchdown_then_holds_disarmed_until_the_request_drops() {
    let (mut failsafe, script) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    run(
        &mut failsafe,
        losing(|h| h.horizontal = false),
        &hovering(),
        LOST_TICKS,
    );
    assert!(failsafe.is_landing());
    // Trusted again: the land carries on.
    let descending = VehicleState {
        velocity_mps: Vec3::new(0.0, 0.0, -0.7),
        ..hovering()
    };
    let command = run(&mut failsafe, TRUSTED, &descending, 10);
    check!(command.arm && command.input.mode() == ControlMode::Land);
    let command = run(&mut failsafe, TRUSTED, &hovering(), 20);
    check!(!command.arm, "touched down");
    check!(!failsafe.is_landing());
    // The request still stands: held disarmed, until it drops and comes back.
    check!(!run(&mut failsafe, TRUSTED, &hovering(), 5).arm);
    check!(failsafe.holds_disarmed());
    script.arm.set(false);
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    script.arm.set(true);
    let command = run(&mut failsafe, TRUSTED, &hovering(), 1);
    check!(command.arm && command.input == waypoint());
}

#[test]
fn the_pilot_ends_the_land_in_a_mode_that_needs_no_position() {
    let attitude = ControlInput::Attitude(AttitudeCommand::default());
    let primary = Some(FailsafeState::Primary);
    // (what, who flies, what they fly, ends the land)
    let rows = [
        ("an altitude hold", primary, hover(), true),
        ("a waypoint at no position", primary, hold_altitude(), true),
        ("attitude, no failsafe", None, attitude, true),
        ("a land at no position", primary, land_level(), true),
        ("a waypoint to a position", primary, waypoint(), false),
        ("a land at a position", primary, land_at_a_position(), false),
        (
            "the fallback's hold at no position",
            Some(FailsafeState::Fallback),
            hold_altitude(),
            false,
        ),
        (
            "the fallback, awaiting sticks",
            Some(FailsafeState::AwaitingSticks),
            hover(),
            false,
        ),
    ];
    let no_position = losing(|h| h.horizontal = false);
    for (what, flying, input, ends) in rows {
        let (mut failsafe, script) = failsafe_over(waypoint());
        run(&mut failsafe, TRUSTED, &hovering(), 1);
        run(&mut failsafe, no_position, &hovering(), LOST_TICKS);
        assert!(failsafe.is_landing(), "{what}");
        script.flying.set(flying);
        script.input.set(input);
        let command = run(&mut failsafe, no_position, &hovering(), 1);
        check!(command.arm, "{what}");
        check!(failsafe.is_landing() == !ends, "{what}");
        let flies = if ends { input } else { land_level() };
        // Debug, since NaN never equals itself.
        check!(
            format!("{:?}", command.input) == format!("{flies:?}"),
            "{what}"
        );
    }
}

#[test]
fn a_waypoint_after_the_pilot_ends_the_land_lands_again_on_a_lost_position() {
    let (mut failsafe, script) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    let no_position = losing(|h| h.horizontal = false);
    run(&mut failsafe, no_position, &hovering(), LOST_TICKS);
    script.input.set(hover());
    run(&mut failsafe, no_position, &hovering(), 1);
    assert!(!failsafe.is_landing());
    script.input.set(waypoint());
    run(&mut failsafe, no_position, &hovering(), LOST_TICKS - 2);
    check!(!failsafe.is_landing(), "before the loss has lasted");
    run(&mut failsafe, no_position, &hovering(), 2);
    check!(failsafe.is_landing());
}

#[test]
fn a_disarm_is_honored_while_landing_and_ends_the_land() {
    let (mut failsafe, script) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    run(
        &mut failsafe,
        EstimatorHealth::default(),
        &hovering(),
        LOST_TICKS,
    );
    assert!(failsafe.is_landing());
    script.arm.set(false);
    check!(!run(&mut failsafe, EstimatorHealth::default(), &hovering(), 1).arm);
    check!(!failsafe.is_landing());
}

#[test]
fn passes_the_inner_failsafe_state_through() {
    let (mut failsafe, _) = failsafe_over(waypoint());
    run(&mut failsafe, TRUSTED, &hovering(), 1);
    run(
        &mut failsafe,
        EstimatorHealth::default(),
        &hovering(),
        LOST_TICKS,
    );
    assert!(failsafe.is_landing());
    check!(failsafe.failsafe() == Some(FailsafeState::Primary));
}

#[test]
fn rejects_an_invalid_config() {
    for lost_for_s in [-1.0, f32::NAN, f32::INFINITY] {
        let config = EstimatorFailsafeConfig {
            lost_for_s,
            ..Default::default()
        };
        check!(config.validate().is_err(), "{lost_for_s}");
        let (failsafe, script) = failsafe_over(hover());
        drop(failsafe);
        check!(
            EstimatorFailsafe::new(Scripted(script), config).is_err(),
            "{lost_for_s}"
        );
    }
}
