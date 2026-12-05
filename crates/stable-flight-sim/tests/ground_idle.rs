//! Ground idle on the sim's copters: guidance reads the ground in altitude-hold, waypoint, and land
//! flight, marks the setpoint idle there up to liftoff, and the stabilizer holds its integrals
//! out of the moments meanwhile (#395, #397, #443, #717).

mod common;

use std::cell::Cell;
use std::rc::Rc;

use assert2::check;
use stable_flight::{
    AltitudeHoldCommand, Command, Commander, ControlInput, LandCommand, TelemetryPublisher,
    TelemetryRecord, Vec2, VehicleState, WaypointCommand, wrap_angle,
};
use stable_flight_sim::airframes;

use common::yaw::{QUADCOPTER_X_YAW_RATE, quadcopter_x_yaw, yaw_trimmed};
use common::{Plant, fly, pipeline};

/// Flies `script(t)`, `t` the seconds since the start.
struct Script<F: FnMut(f32) -> ControlInput> {
    elapsed_s: f32,
    script: F,
}

impl<F: FnMut(f32) -> ControlInput> Script<F> {
    fn new(script: F) -> Self {
        Script {
            elapsed_s: 0.0,
            script,
        }
    }
}

impl<F: FnMut(f32) -> ControlInput> Commander for Script<F> {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        Command::armed((self.script)(self.elapsed_s))
    }
}

/// The last tick's thrust, yaw moment, and ground reading.
#[derive(Clone, Default)]
struct Watch {
    thrust: Rc<Cell<f32>>,
    yaw_moment: Rc<Cell<f32>>,
    landed: Rc<Cell<Option<bool>>>,
}

impl TelemetryPublisher for Watch {
    fn publish(&mut self, record: &TelemetryRecord) {
        self.thrust.set(record.control.thrust);
        self.yaw_moment.set(record.control.moments.z);
        self.landed.set(record.landed);
    }
}

/// Height, in m, past which the vehicle has left the ground (the sim's ground is at 0).
const OFF_THE_GROUND_M: f32 = 0.02;

/// Most a land held armed may take from touching the ground to idling, in s: measured 1.36 s,
/// the target running a quarter of the leash below the stopped vehicle (0.36 s at the 0.7 m/s
/// land speed) and then the 1 s touchdown hold, ArduPilot's `LAND_DETECTOR_TRIGGER_SEC` and
/// PX4's multicopter land detector; 1.5 s leaves 0.14 s.
const LAND_TO_IDLE_S: f32 = 1.5;

/// A land held armed (as a link's is: nothing on the flight controller disarms it) idles on the
/// ground within [`LAND_TO_IDLE_S`] of touching it, at zero thrust, and stays idle, reporting
/// landed (#395).
#[test]
fn a_land_held_armed_idles_on_the_ground() {
    const LAND_AT_S: f32 = 10.0;
    let script = Script::new(|t| {
        if t < LAND_AT_S {
            ControlInput::Waypoint(WaypointCommand {
                altitude_m: 3.0,
                ..Default::default()
            })
        } else {
            ControlInput::Land(LandCommand {
                position_m: Vec2::zeros(),
            })
        }
    });
    let watch = Watch::default();
    let mut flight_loop = pipeline(&Plant::clean(airframes::quad_x()), script, watch.clone());
    let mut contact_s = None;
    let mut idle_s = None;
    let mut left_idle = false;
    fly(&mut flight_loop, 25.0, |flight_loop, t| {
        let on_ground = flight_loop.state().position_m.z < OFF_THE_GROUND_M;
        if t > LAND_AT_S && on_ground {
            contact_s.get_or_insert(t);
        }
        let idle = flight_loop.setpoint().idle();
        match (contact_s, idle_s) {
            (Some(_), None) if idle => idle_s = Some(t),
            (_, Some(_)) => left_idle |= !idle || watch.thrust.get() != 0.0,
            _ => {}
        }
    });
    let contact_s = contact_s.expect("landed");
    let to_idle_s = idle_s.expect("idled") - contact_s;
    check!(to_idle_s < LAND_TO_IDLE_S, "{to_idle_s} s");
    check!(!left_idle, "idle at zero thrust from then on");
    check!(watch.landed.get() == Some(true));
}

/// Armed on the ground, a waypoint at the ground's height idles the motors at zero thrust,
/// reporting landed; one above lifts the vehicle off, flying (not idle) from the first tick so
/// the integrals build against the ground as they would in the air, and reporting landed until
/// it climbs off (#395).
#[test]
fn a_waypoint_on_the_ground_idles_and_one_above_lifts_off() {
    const CLIMB_AT_S: f32 = 3.0;
    let script = Script::new(|t| {
        ControlInput::Waypoint(WaypointCommand {
            altitude_m: if t < CLIMB_AT_S { 0.0 } else { 3.0 },
            ..Default::default()
        })
    });
    let watch = Watch::default();
    let mut flight_loop = pipeline(&Plant::clean(airframes::quad_x()), script, watch.clone());
    let mut idled_at_zero = true;
    let mut flew_while_climbing = true;
    let mut landed_on_the_ground = true;
    let mut liftoff_s = None;
    fly(&mut flight_loop, 6.0, |flight_loop, t| {
        let state = flight_loop.state();
        let idle = flight_loop.setpoint().idle();
        let landed = watch.landed.get();
        // A tick clear of the switch: the script's clock and this one round apart.
        let tick_s = common::TICK.as_secs_f32();
        if t < CLIMB_AT_S - tick_s {
            idled_at_zero &= idle && watch.thrust.get() == 0.0 && landed == Some(true);
        }
        if t < CLIMB_AT_S + tick_s {
            return;
        }
        flew_while_climbing &= !idle;
        if state.position_m.z == 0.0 {
            landed_on_the_ground &= landed == Some(true);
        }
        if landed == Some(false) {
            liftoff_s.get_or_insert(t);
        }
    });
    check!(idled_at_zero);
    check!(flew_while_climbing);
    check!(landed_on_the_ground);
    check!(liftoff_s.is_some(), "lifted off");
    check!(watch.landed.get() == Some(false));
}

/// Armed on the ground under a waypoint within a quarter of the leash above it, QuadCopterX's
/// yaw under its trim idles at zero thrust on every tick, reading landed, rather than hopping
/// off and cutting thrust each time it crosses the target (18.6° to 42° of heading swing); a
/// waypoint past the margin lifts it off and never idles on the way, even one just past it,
/// which it nears before it reads airborne (0.28 m idled and fell back 59 times) (#395).
#[test]
fn a_waypoint_just_above_the_ground_idles_there() {
    // (waypoint altitude m, stays idle on the ground)
    let cases = [
        (0.005, true),
        (0.1, true),
        (0.2, true),
        (0.26, false),
        (0.28, false),
        (0.3, false),
        (0.35, false),
    ];
    for (altitude_m, stays) in cases {
        let script = Script::new(move |_| {
            ControlInput::Waypoint(WaypointCommand {
                altitude_m,
                ..Default::default()
            })
        });
        let plant = yaw_trimmed(quadcopter_x_yaw(QUADCOPTER_X_YAW_RATE));
        let watch = Watch::default();
        let mut flight_loop = pipeline(&plant, script, watch.clone());
        let (mut idle_ticks, mut ticks) = (0, 0);
        fly(&mut flight_loop, 10.0, |flight_loop, _| {
            ticks += 1;
            idle_ticks += usize::from(flight_loop.setpoint().idle() && watch.thrust.get() == 0.0);
        });
        let expected = if stays { ticks } else { 0 };
        check!(
            idle_ticks == expected,
            "{altitude_m} m: {idle_ticks} of {ticks} idle"
        );
        check!(watch.landed.get() == Some(stays), "{altitude_m} m");
    }
}

/// Most a waypoint descent to the ground's height may take from touching the ground to idling,
/// in s: measured 1.40 s (quad_x), 1.43 s (heavy_quad), and 1.47 s (alia250_hover), the
/// target aimed half a leash below the ground and the 1 s touchdown hold; 1.6 s leaves 0.13 s.
const WAYPOINT_TO_IDLE_S: f32 = 1.6;

/// From 3 m, a waypoint at or within a quarter of the leash above the ground it was armed on
/// idles within [`WAYPOINT_TO_IDLE_S`] of touching it, reading landed, and the next waypoint
/// lifts it off; one past the margin never idles. The target stopped at the waypoint would
/// read no touchdown, so it aims below the ground (#717).
#[test]
fn a_waypoint_descent_to_the_grounds_height_idles_there() {
    const DESCEND_AT_S: f32 = 10.0;
    const CLIMB_AT_S: f32 = 25.0;
    let airframes = [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
        ("alia250_hover", airframes::alia250_hover()),
    ];
    // (waypoint altitude m, idles)
    let cases = [(0.0, true), (0.25, true), (0.26, false)];
    for (name, airframe) in airframes {
        for (altitude_m, idles) in cases {
            let script = Script::new(move |t| {
                let altitude_m = match t {
                    t if t < DESCEND_AT_S => 3.0,
                    t if t < CLIMB_AT_S => altitude_m,
                    _ => 2.0,
                };
                ControlInput::Waypoint(WaypointCommand {
                    altitude_m,
                    ..Default::default()
                })
            });
            let watch = Watch::default();
            let mut flight_loop = pipeline(&Plant::clean(airframe), script, watch.clone());
            let (mut contact_s, mut idle_s, mut landed) = (None, None, None);
            let mut lifted_off = false;
            fly(&mut flight_loop, CLIMB_AT_S + 5.0, |flight_loop, t| {
                let z = flight_loop.state().position_m.z;
                if t > CLIMB_AT_S {
                    lifted_off |= z > 1.0;
                    return;
                }
                if t > DESCEND_AT_S && z < OFF_THE_GROUND_M {
                    contact_s.get_or_insert(t);
                }
                if flight_loop.setpoint().idle() && watch.thrust.get() == 0.0 {
                    idle_s.get_or_insert(t);
                }
                landed = watch.landed.get();
            });
            let case = format!("{name}, {altitude_m} m");
            check!(lifted_off, "{case}");
            if !idles {
                check!(idle_s.is_none(), "{case}");
                continue;
            }
            let to_idle_s = idle_s
                .zip(contact_s)
                .map(|(idle_s, contact_s)| idle_s - contact_s);
            check!(
                to_idle_s.is_some_and(|s| s < WAYPOINT_TO_IDLE_S),
                "{case}: {to_idle_s:?} s"
            );
            check!(landed == Some(true), "{case}");
        }
    }
}

/// Most QuadCopterX's heading may swing in the 8 s after a liftoff from ground idle, armed
/// since its last flight, in degrees: measured 0.91° with the integrals held through ground
/// idle, against 3.24° with them cleared at idle; 2° leaves about 2× margin. The first liftoff
/// after arming rebuilds it whatever ground idle does (#712).
const SECOND_LIFTOFF_SWING_DEG: f32 = 2.0;

/// Seconds after a liftoff the heading swing is watched over.
const SWING_WATCH_S: f32 = 8.0;

/// QuadCopterX's yaw under its trim (#192), hopping twice in altitude hold without disarming:
/// the second liftoff starts from the yaw trim the first flight built, so the heading holds
/// within [`SECOND_LIFTOFF_SWING_DEG`] (#397).
#[test]
fn a_second_liftoff_keeps_the_yaw_trim() {
    let plant = yaw_trimmed(quadcopter_x_yaw(QUADCOPTER_X_YAW_RATE));
    // Idle, a 6 s throttle-up to 0.6 of climb stick, a hold, down to idle on the ground; again.
    let script = Script::new(|t| {
        let climb = match t {
            t if t < 10.0 => -1.0,
            t if t < 16.0 => (t - 10.0) / 6.0 * 0.6,
            t if t < 18.0 => 0.6,
            t if t < 50.0 => 0.0,
            t if t < 70.0 => -1.0,
            t if t < 76.0 => (t - 70.0) / 6.0 * 0.6,
            t if t < 78.0 => 0.6,
            _ => 0.0,
        };
        ControlInput::AltitudeHold(AltitudeHoldCommand {
            climb,
            ..Default::default()
        })
    });
    let mut flight_loop = pipeline(&plant, script, Watch::default());
    // (liftoff time s, heading at liftoff rad, largest swing deg)
    let mut liftoffs: Vec<(f32, f32, f32)> = Vec::new();
    let mut airborne = false;
    fly(&mut flight_loop, 90.0, |flight_loop, t| {
        let state = flight_loop.state();
        if !airborne && state.position_m.z > OFF_THE_GROUND_M {
            liftoffs.push((t, state.heading_rad, 0.0));
        }
        airborne = state.position_m.z > OFF_THE_GROUND_M;
        if let Some((liftoff_s, heading_rad, swing_deg)) = liftoffs.last_mut()
            && t - *liftoff_s < SWING_WATCH_S
        {
            let off_deg = wrap_angle(state.heading_rad - *heading_rad)
                .to_degrees()
                .abs();
            *swing_deg = swing_deg.max(off_deg);
        }
    });
    check!(liftoffs.len() == 2, "{liftoffs:?}");
    let second_deg = liftoffs.get(1).map_or(f32::NAN, |liftoff| liftoff.2);
    check!(second_deg < SECOND_LIFTOFF_SWING_DEG, "{liftoffs:?}");
}

/// Landed with the heading target well off the vehicle's (the yaw stick held through the
/// touchdown, the vehicle stopped turning on the ground), the yaw moment at idle is 0, and the
/// next takeoff holds the heading it landed at within the calm-air band (#443).
#[test]
fn a_landing_off_heading_leaves_no_yaw_moment_at_idle() {
    const LIFT_AT_S: f32 = 25.0;
    let script = Script::new(|t| {
        let (climb, yaw) = match t {
            t if t < 3.0 => (1.0, 0.0),
            t if t < 8.0 => (0.0, 0.0),
            t if t < 12.0 => (-1.0, 0.0),
            // Yawing through the touchdown: the target runs ahead of the stopped heading.
            t if t < 16.0 => (-1.0, 1.0),
            t if t < LIFT_AT_S => (-1.0, 0.0),
            t if t < 28.0 => (0.6, 0.0),
            _ => (0.0, 0.0),
        };
        ControlInput::AltitudeHold(AltitudeHoldCommand {
            climb,
            yaw,
            ..Default::default()
        })
    });
    let watch = Watch::default();
    let mut flight_loop = pipeline(&Plant::clean(airframes::quad_x()), script, watch.clone());
    let mut largest_error_deg: f32 = 0.0;
    let mut idle_moment_max: f32 = 0.0;
    let mut idle_ticks = 0;
    let mut landed_rad = f32::NAN;
    let mut swing_deg: f32 = 0.0;
    let mut liftoff_s = None;
    fly(&mut flight_loop, 40.0, |flight_loop, t| {
        let state = flight_loop.state();
        let setpoint = flight_loop.setpoint();
        if t < LIFT_AT_S && setpoint.idle() {
            idle_ticks += 1;
            idle_moment_max = idle_moment_max.max(watch.yaw_moment.get().abs());
            landed_rad = state.heading_rad;
        } else if t < LIFT_AT_S
            && let stable_flight::Setpoint::Attitude(attitude) = setpoint
            && state.position_m.z < OFF_THE_GROUND_M
        {
            let error_deg = wrap_angle(attitude.heading_rad - state.heading_rad).to_degrees();
            largest_error_deg = largest_error_deg.max(error_deg.abs());
        }
        if t > LIFT_AT_S && state.position_m.z > OFF_THE_GROUND_M {
            liftoff_s.get_or_insert(t);
        }
        if liftoff_s.is_some_and(|liftoff_s| t - liftoff_s < SWING_WATCH_S) {
            let off_deg = wrap_angle(state.heading_rad - landed_rad)
                .to_degrees()
                .abs();
            swing_deg = swing_deg.max(off_deg);
        }
    });
    check!(largest_error_deg > 30.0, "landed {largest_error_deg}° off");
    check!(idle_ticks > 0);
    check!(
        idle_moment_max < 1e-3,
        "yaw moment {idle_moment_max} at idle"
    );
    check!(liftoff_s.is_some());
    check!(
        swing_deg < common::CALM_ANGLE_DEG,
        "{swing_deg}° from the landed heading"
    );
}
