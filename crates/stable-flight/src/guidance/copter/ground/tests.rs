use assert2::check;

use super::*;
use crate::guidance::copter::CopterGuidanceConfig;
use crate::{
    AltitudeHoldCommand, AttitudeCommand, ControlInput, FlightRegime, Guidance, LandCommand,
    Setpoint, Vec3, WaypointCommand,
};

/// `validate` rejects an invalid touchdown and a grounded target share outside `(0, 1]`.
#[test]
fn config_validation() {
    let good = GroundConfig::default();
    check!(good.validate() == Ok(()));
    let rows = [
        (
            "hold_s",
            GroundConfig {
                touchdown: TouchdownConfig {
                    hold_s: 0.0,
                    ..good.touchdown
                },
                ..good
            },
        ),
        (
            "grounded_target_share",
            GroundConfig {
                grounded_target_share: 0.0,
                ..good
            },
        ),
        (
            "grounded_target_share",
            GroundConfig {
                grounded_target_share: 1.5,
                ..good
            },
        ),
    ];
    for (field, config) in rows {
        let error = config.validate().expect_err("invalid");
        check!(error.field == field, "{config:?}");
    }
    let mut guidance = CopterGuidanceConfig::default();
    guidance.ground.grounded_target_share = 0.0;
    let error = guidance.validate().expect_err("invalid");
    check!(error.section == Some("ground"));
}

const DT: f32 = 0.01;

/// Level at `altitude_m`, climbing at `climb_mps` (up positive), facing 0.7 rad.
fn at(altitude_m: f32, climb_mps: f32) -> VehicleState {
    VehicleState {
        position_m: Vec3::new(0.0, 0.0, altitude_m),
        velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
        heading_rad: 0.7,
        ..Default::default()
    }
}

/// Attitude flight at a throttle above idle.
fn flying() -> ControlInput {
    ControlInput::Attitude(AttitudeCommand {
        throttle: 0.5,
        ..Default::default()
    })
}

/// Guidance armed on the ground at 0 m.
fn armed_on_ground() -> CopterGuidance {
    let mut guidance = CopterGuidance::new(CopterGuidanceConfig::default());
    guidance.prime(&at(0.0, 0.0));
    guidance
}

fn guide(guidance: &mut CopterGuidance, input: &ControlInput, state: &VehicleState) -> Setpoint {
    guidance.guide(DT, FlightRegime::Copter, input, state)
}

fn land() -> ControlInput {
    ControlInput::Land(LandCommand::default())
}

fn waypoint_at(altitude_m: f32) -> ControlInput {
    ControlInput::Waypoint(WaypointCommand {
        altitude_m,
        ..Default::default()
    })
}

/// Flies `input` with the vehicle held at `state` for up to `seconds`, returning how long it
/// took to idle, if it did.
fn seconds_to_idle(
    guidance: &mut CopterGuidance,
    input: &ControlInput,
    state: &VehicleState,
    seconds: f32,
) -> Option<f32> {
    (1..=(seconds / DT) as usize)
        .find(|_| guide(guidance, input, state).idle())
        .map(|tick| tick as f32 * DT)
}

/// A land, or a descent toward a waypoint below the ground, that the ground stops idles there
/// at zero thrust once the target has run a quarter of the leash below and the vehicle held
/// still for the touchdown hold, wherever the ground is: over where guidance was primed, or on
/// a roof 20 m above it. The altitude target and loop clear, and guidance reports landed.
#[test]
fn a_descent_the_ground_stops_lands_it() {
    // (case, input, ground altitude)
    let cases = [
        ("land", land(), 0.0),
        ("waypoint below the ground", waypoint_at(-5.0), 0.0),
        ("land on a roof", land(), 20.0),
    ];
    for (case, input, ground_m) in cases {
        let mut guidance = armed_on_ground();
        // Flying just over the ground: not landed on entry.
        guide(&mut guidance, &flying(), &at(ground_m, 0.0));
        guide(&mut guidance, &input, &at(ground_m, 0.0));
        check!(guidance.landed() == Some(false), "{case}");
        let idle_s = seconds_to_idle(&mut guidance, &input, &at(ground_m, 0.0), 5.0);
        // The target sinks to a quarter of the 1 m leash below, then the 1 s hold.
        check!(
            idle_s.is_some_and(|s| s > 1.0 && s < 2.5),
            "{case}: {idle_s:?}"
        );
        let setpoint = guide(&mut guidance, &input, &at(ground_m, 0.0));
        check!(setpoint.idle() && setpoint.thrust() == 0.0, "{case}");
        check!(guidance.landed() == Some(true), "{case}");
        check!(guidance.altitude == AltitudeController::default(), "{case}");
    }
}

/// A level target below the vehicle (a waypoint it overshot, sinking back slower than
/// `stopped_mps` while something else holds it up) never reads a touchdown: only a descending
/// target does. Neither does any target while a VTOL flies outside hover, its wing able to
/// hold it up.
#[test]
fn a_level_target_or_flight_outside_hover_never_lands() {
    // (case, input, outside hover)
    let cases = [
        ("level target 0.5 m below", waypoint_at(2.5), false),
        ("land outside hover", land(), true),
    ];
    for (case, input, outside_hover) in cases {
        let mut guidance = armed_on_ground();
        guidance.set_outside_hover(outside_hover);
        // Arrived at 2.5 m, then held 0.5 m over it.
        guide(&mut guidance, &flying(), &at(2.5, 0.0));
        for _ in 0..(5.0 / DT) as usize {
            guide(&mut guidance, &input, &at(2.5, 0.0));
        }
        let idle_s = seconds_to_idle(&mut guidance, &input, &at(3.0, -0.05), 5.0);
        check!(idle_s.is_none(), "{case}: {idle_s:?}");
        check!(guidance.landed() == Some(false), "{case}");
    }
}

/// Armed on the ground, a waypoint below a quarter of the leash above it idles at zero thrust;
/// one higher lifts off, flying, and guidance reads landed until the vehicle climbs off.
#[test]
fn a_waypoint_from_the_ground_idles_or_lifts_off() {
    // (case, waypoint altitude, idle)
    let cases = [
        ("on the ground", 0.0, true),
        ("below", -1.0, true),
        ("just above", 0.005, true),
        ("within the margin", 0.24, true),
        ("past the margin", 0.26, false),
        ("above", 3.0, false),
    ];
    for (case, altitude_m, idle) in cases {
        let mut guidance = armed_on_ground();
        let setpoint = guide(&mut guidance, &waypoint_at(altitude_m), &at(0.0, 0.0));
        check!(setpoint.idle() == idle, "{case}");
        check!((setpoint.thrust() == 0.0) == idle, "{case}");
        check!(guidance.landed() == Some(true), "{case}");
    }
    let mut guidance = armed_on_ground();
    guide(&mut guidance, &waypoint_at(3.0), &at(0.0, 0.0));
    guide(&mut guidance, &waypoint_at(3.0), &at(0.01, 0.3));
    check!(guidance.landed() == Some(false), "climbed off");

    // A waypoint at the ground's height, the altitude estimate noisy by ±2 cm: idle every tick.
    let mut guidance = armed_on_ground();
    for tick in 0..500 {
        let noise_m = if tick % 2 == 0 { 0.02 } else { -0.02 };
        let setpoint = guide(&mut guidance, &waypoint_at(0.0), &at(noise_m, 0.0));
        check!(setpoint.idle() && setpoint.thrust() == 0.0, "tick {tick}");
    }
}

/// A waypoint descent from the air to within a quarter of the leash of the known ground (where
/// guidance was primed on the ground, or last read landed) aims half a leash below it, so the
/// ground stops a still-descending target and it idles. A waypoint past the margin, or over
/// ground lower than the known one, hovers and never idles, its target no deeper than the aim
/// (#717).
#[test]
fn a_waypoint_at_the_known_grounds_height_lands_from_the_air() {
    // (case, ground the vehicle last landed on, waypoint, vehicle held at, idles)
    let cases = [
        ("at the primed ground", None, 0.0, 0.0, true),
        ("within the margin", None, 0.25, 0.0, true),
        ("past the margin", None, 0.26, 0.26, false),
        (
            "over ground lower than the known one",
            None,
            0.0,
            -0.5,
            false,
        ),
        ("on a roof it landed on", Some(20.0), 20.0, 20.0, true),
    ];
    for (case, roof_m, waypoint_m, held_m, idles) in cases {
        let mut guidance = armed_on_ground();
        if let Some(roof_m) = roof_m {
            guide(&mut guidance, &flying(), &at(roof_m, 0.0));
            seconds_to_idle(&mut guidance, &land(), &at(roof_m, 0.0), 5.0);
            check!(guidance.landed() == Some(true), "{case}");
            // Lifted off and flown on.
            guide(&mut guidance, &flying(), &at(roof_m + 3.0, 0.0));
        }
        // Arriving from 3 m over the waypoint.
        guide(&mut guidance, &flying(), &at(held_m + 3.0, 0.0));
        let input = waypoint_at(waypoint_m);
        for _ in 0..(3.0 / DT) as usize {
            guide(&mut guidance, &input, &at(held_m + 3.0, -1.0));
        }
        let idle_s = seconds_to_idle(&mut guidance, &input, &at(held_m, 0.0), 10.0);
        check!(idle_s.is_some() == idles, "{case}: {idle_s:?}");
        if !idles {
            // Past the margin the target stops at the waypoint; within it, at the aim.
            let floor_m = if waypoint_m > 0.25 { waypoint_m } else { -0.5 };
            let target_m = guidance.altitude_target_m.unwrap_or(f32::NAN);
            check!(target_m >= floor_m - 1e-4, "{case}: {target_m}");
        }
    }
    // A NaN waypoint passes through unaimed.
    check!(armed_on_ground().aimed_waypoint_m(f32::NAN).is_nan());
}

/// The ground reading carries among altitude-hold, waypoint, and land flight, as the altitude
/// target does: landed on the stick, a land idles at once. Attitude flight reads no ground, and
/// leaving for it forgets the reading.
#[test]
fn the_ground_reading_carries_among_flights_that_read_it() {
    let mut guidance = armed_on_ground();
    let stick_down = ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb: -1.0,
        ..Default::default()
    });
    check!(guide(&mut guidance, &stick_down, &at(0.0, 0.0)).idle());
    check!(guidance.landed() == Some(true));
    check!(guide(&mut guidance, &land(), &at(0.0, 0.0)).idle());

    let attitude = ControlInput::Attitude(AttitudeCommand {
        throttle: 0.5,
        ..Default::default()
    });
    guide(&mut guidance, &attitude, &at(0.0, 0.0));
    check!(guidance.landed() == None);
}

/// An idle setpoint's heading follows the vehicle's, whatever the flight's heading target was:
/// a yaw stick, or a heading held through a land (#443).
#[test]
fn an_idle_heading_follows_the_vehicle() {
    let yawing_down = ControlInput::AltitudeHold(AltitudeHoldCommand {
        climb: -1.0,
        yaw: 1.0,
        ..Default::default()
    });
    let idle_stick = ControlInput::Attitude(AttitudeCommand {
        yaw: 1.0,
        ..Default::default()
    });
    for input in [yawing_down, idle_stick, land()] {
        let mut guidance = armed_on_ground();
        let turned = VehicleState {
            heading_rad: -2.0,
            ..at(0.0, 0.0)
        };
        let Setpoint::Attitude(setpoint) = guide(&mut guidance, &input, &turned) else {
            unreachable!("attitude setpoints");
        };
        check!(setpoint.idle, "{input:?}");
        check!(setpoint.heading_rad == -2.0, "{input:?}");
    }
}
