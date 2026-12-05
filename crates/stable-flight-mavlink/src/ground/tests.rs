use assert2::check;

use super::*;

#[test]
fn reports_home_and_landed_state_changes_with_height_measured_from_home() {
    use MavLandedState::{
        MAV_LANDED_STATE_IN_AIR as AIR, MAV_LANDED_STATE_ON_GROUND as GROUND,
        MAV_LANDED_STATE_UNDEFINED as UNDEFINED,
    };
    // (armed, altitude_m, expected (home changed, landed changed), expected landed state)
    let ticks = [
        (true, f32::NAN, (true, false), UNDEFINED), // home has no altitude yet: undefined
        (true, 10.0, (true, true), GROUND),         // and latches it at 10 m: height 0
        (true, 10.4, (false, false), GROUND),       // below the takeoff height over home
        (true, 12.0, (false, true), AIR),           // took off
        (true, 11.0, (false, false), AIR),
        (true, 10.1, (false, true), GROUND), // landed
        (false, 10.1, (false, false), GROUND),
        (true, 30.0, (true, false), GROUND), // arming re-latches home: height 0 again
        (true, 30.6, (false, true), AIR),
    ];

    let mut ground = GroundTracker::default();
    for (i, (armed, altitude_m, (home, landed), state)) in ticks.into_iter().enumerate() {
        let changes = ground.update(
            armed,
            ControlMode::Attitude,
            None,
            [0.0, 0.0, altitude_m].into(),
        );
        check!(changes == GroundChanges { home, landed }, "tick {i}");
        check!(ground.landed_state() == state, "tick {i}");
    }
    check!(ground.home_m() == Some([0.0, 0.0, 30.0].into()));
}

#[test]
fn the_landed_state_needs_only_an_altitude() {
    use MavLandedState::{MAV_LANDED_STATE_IN_AIR as AIR, MAV_LANDED_STATE_ON_GROUND as GROUND};
    let mut ground = GroundTracker::default();
    for (altitude_m, expected) in [(10.0, GROUND), (12.0, AIR), (10.1, GROUND)] {
        let position_m = [f32::NAN, f32::NAN, altitude_m].into();
        ground.update(true, ControlMode::Attitude, None, position_m);
        check!(ground.landed_state() == expected, "{altitude_m} m");
    }
    check!((ground.home_altitude_m(), ground.home_m()) == (Some(10.0), None));
}
