use assert2::{assert, check};

use super::*;
use crate::estimation::MagSample;
use crate::estimation::synthetic::{SensorModel, SensorModelConfig};
use crate::estimation::test_support::{
    TICK, heading_error_deg, held, hold, moved_into, ticks, tilt_error_deg, with_horizontal_of,
};
use crate::testing::conformance::{
    BANKED_CLIMB_EAST, CLIMBING, COMBINED_RATES, HEADING_EAST, LEVEL, MOVING_NORTHEAST,
    PITCH_UP_15, ROLL_RIGHT_30, SCENARIOS, YAW_RIGHT_RATE,
};
use crate::testing::ideal_sensors;
use crate::wrap_angle;

/// Long enough at rest for the default window (2 s), with a second to spare.
const ALIGN_S: f32 = 3.0;

/// Everything but horizontal: what IMU, barometer, and magnetometer give.
const NO_HORIZONTAL: EstimatorHealth = EstimatorHealth {
    tilt: true,
    heading: true,
    vertical: true,
    horizontal: false,
};

fn level_imu_only() -> SensorFrame {
    SensorFrame {
        imu: ideal_sensors(&VehicleState::default()).imu,
        ..Default::default()
    }
}

/// Carries on from where `filter` is for `seconds` of `frame`.
fn hold_on(filter: &mut FusionNav, frame: &SensorFrame, seconds: f32) -> VehicleState {
    let mut state = VehicleState::default();
    for _ in 0..ticks(seconds) {
        state = filter.estimate(TICK, frame);
    }
    state
}

#[test]
fn holds_every_scenario_at_rest_once_aligned() {
    for scenario in [
        LEVEL,
        ROLL_RIGHT_30,
        PITCH_UP_15,
        HEADING_EAST,
        BANKED_CLIMB_EAST,
    ] {
        let truth = scenario.expected_state();
        for seconds in [ALIGN_S, 30.0] {
            let mut filter = FusionNav::default();
            let mut sensors = SensorModel::new(SensorModelConfig::noise_free());
            let state = held(&mut filter, &mut sensors, &truth, seconds);
            let result = scenario.check(&with_horizontal_of(&scenario, state));
            check!(result.is_ok(), "{} {seconds} s: {result:?}", scenario.name);
            check!(
                filter.health() == NO_HORIZONTAL,
                "{} {seconds} s",
                scenario.name
            );
        }
    }
}

#[test]
fn follows_the_motion_into_every_moving_scenario() {
    for scenario in [CLIMBING, YAW_RIGHT_RATE, COMBINED_RATES] {
        let result = scenario.check(&moved_into(FusionNav::default(), &scenario));
        check!(result.is_ok(), "{}: {result:?}", scenario.name);
    }
}

/// A push the accelerometer alone can't tell from tilt: the filter reads most of it as the
/// change in velocity it is, where the complementary filter reads 3–6° of tilt.
#[test]
fn a_sustained_horizontal_acceleration_reads_as_little_tilt() {
    let state = moved_into(FusionNav::default(), &MOVING_NORTHEAST);
    let error_deg = tilt_error_deg(&state, &MOVING_NORTHEAST.expected_state());
    // All of it would be atan(1.58 / 9.81) = 9.2°; measured 0.57°, under twice that.
    check!(error_deg < 1.0, "{error_deg}°");
}

#[test]
fn the_scenario_tests_cover_every_scenario() {
    check!(SCENARIOS.len() == 9, "add the new scenario to a test above");
}

#[test]
fn is_level_and_not_ready_while_aligning() {
    let truth = ROLL_RIGHT_30.expected_state();
    let frame = ideal_sensors(&VehicleState {
        angular_velocity_radps: Vec3::new(0.0, 0.0, 0.1),
        ..truth.clone()
    });
    let mut filter = FusionNav::default();
    let state = hold(&mut filter, &frame, 1.0);

    check!(!filter.is_aligned());
    check!(filter.health() == EstimatorHealth::default());
    check!(state.attitude == UnitQuaternion::identity());
    check!(state.angular_velocity_radps == Vec3::new(0.0, 0.0, 0.1)); // the raw gyro
    check!(state.position_m.z == truth.position_m.z); // the barometer's
    check!(state.position_m.x.is_nan() && state.position_m.y.is_nan());
    check!(state.velocity_mps.iter().all(|v| v.is_nan()));
}

#[test]
fn becomes_ready_once_the_window_is_long_enough() {
    let mut filter = FusionNav::default();
    let frame = ideal_sensors(&VehicleState::default());
    let window_s = Config::default().init.min_duration.as_secs();
    hold(&mut filter, &frame, window_s - 0.1);
    check!(!filter.is_aligned());
    hold_on(&mut filter, &frame, 0.2);
    check!(filter.is_aligned());
    check!(!filter.health().tilt); // not yet held for tilt_hold_s
    hold_on(&mut filter, &frame, DEFAULT_TILT_HOLD_S);
    check!(filter.health() == NO_HORIZONTAL);
}

#[test]
fn starts_from_a_window_that_moved_and_converges() {
    // Turning at 20°/s about down through the whole window.
    let turning = |t_s: f32| VehicleState {
        attitude: UnitQuaternion::from_euler_angles(0.0, 0.0, 0.35 * t_s),
        angular_velocity_radps: Vec3::new(0.0, 0.0, 0.35),
        heading_rad: wrap_angle(0.35 * t_s),
        ..Default::default()
    };
    let mut filter = FusionNav::default();
    let mut sensors = SensorModel::new(SensorModelConfig::noise_free());
    filter.estimate(
        Duration::ZERO,
        &sensors.sample(Duration::ZERO, &turning(0.0)),
    );
    let mut t_s = 0.0;
    while !filter.is_aligned() && t_s < 10.0 {
        t_s += TICK.as_secs_f32();
        filter.estimate(TICK, &sensors.sample(TICK, &turning(t_s)));
    }
    assert!(filter.is_aligned(), "never started");

    // Then still, pointing wherever it stopped.
    let still = VehicleState {
        angular_velocity_radps: Vec3::zeros(),
        ..turning(t_s)
    };
    let state = held(&mut filter, &mut sensors, &still, 30.0);
    check!(filter.health() == NO_HORIZONTAL);
    check!(tilt_error_deg(&state, &still) < 1.0);
    check!(heading_error_deg(&state, &still) < 2.0);
}

/// A takeoff, true state at `t_s`: up at 7 m/s² for 1.3 s, 9.1 m/s to 4 s, then slowing to a
/// stop at 44 m by 7 s; what RealFlight's QuadCopterX flies at the start of a figure-eight.
fn takeoff(t_s: f32) -> VehicleState {
    let (altitude_m, climb_mps, up_mps2) = if t_s < 1.3 {
        (0.5 * 7.0 * t_s * t_s, 7.0 * t_s, 7.0)
    } else if t_s < 4.0 {
        (5.9 + 9.1 * (t_s - 1.3), 9.1, 0.0)
    } else if t_s < 7.0 {
        let u_s = t_s - 4.0;
        (
            30.5 + 9.1 * u_s - 0.5 * 3.03 * u_s * u_s,
            9.1 - 3.03 * u_s,
            -3.03,
        )
    } else {
        (44.1, 0.0, 0.0)
    };
    VehicleState {
        position_m: Vec3::new(0.0, 0.0, altitude_m),
        velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
        acceleration_mps2: Vec3::new(0.0, 0.0, up_mps2),
        ..Default::default()
    }
}

/// Flies `filter` through [`takeoff`] for `seconds`, calling `each` with the time, the
/// filter, the estimate, and the truth every tick.
fn fly_takeoff(
    filter: &mut FusionNav,
    seconds: f32,
    mut each: impl FnMut(f32, &FusionNav, &VehicleState, &VehicleState),
) {
    let mut sensors = SensorModel::new(SensorModelConfig::noise_free());
    filter.estimate(
        Duration::ZERO,
        &sensors.sample(Duration::ZERO, &takeoff(0.0)),
    );
    for i in 1..ticks(seconds) {
        let t_s = i as f32 * TICK.as_secs_f32();
        let truth = takeoff(t_s);
        let state = filter.estimate(TICK, &sensors.sample(TICK, &truth));
        each(t_s, filter, &state, &truth);
    }
}

#[test]
fn waits_out_a_steady_climb_before_starting() {
    // The IMU reads a steady 9.1 m/s climb as rest. Started from it, the filter took the climb
    // as zero, rejected the barometer for 20 s, and called the height healthy 16.8 m off (#92).
    let mut filter = FusionNav::default();
    let mut worst_healthy_m: f32 = 0.0;
    let mut aligned_in_climb = false;
    fly_takeoff(&mut filter, 30.0, |t_s, filter, state, truth| {
        aligned_in_climb |= filter.is_aligned() && t_s < 4.0;
        if filter.health().vertical {
            let error_m = (state.position_m.z - truth.position_m.z).abs();
            worst_healthy_m = worst_healthy_m.max(error_m);
        }
    });
    check!(!aligned_in_climb);
    check!(filter.is_aligned());
    check!(filter.health().vertical);
    // Measured 0.00 m.
    check!(worst_healthy_m < 0.5, "healthy {worst_healthy_m} m off");
}

#[test]
fn distrusts_the_height_once_the_barometer_is_rejected() {
    // Started in the climb, which no spread limit stops here.
    let mut filter = FusionNav::new(FusionNavConfig {
        window_baro_spread_m: 1e3,
        ..Default::default()
    });
    let mut first_rejected_s = None;
    let mut healthy_until_s: f32 = 0.0;
    fly_takeoff(&mut filter, 10.0, |t_s, filter, _, _| {
        if filter
            .filter()
            .diagnostics()
            .baro_altitude
            .consecutive_rejections
            > 0
        {
            first_rejected_s.get_or_insert(t_s);
        }
        if filter.health().vertical {
            healthy_until_s = t_s;
        }
    });
    let first_rejected_s = first_rejected_s.unwrap_or(f32::INFINITY);
    // Measured: rejected from 4.2 s on; healthy to 4.7 s, where the 5 s timeout alone kept it
    // healthy to 9.2 s.
    check!(first_rejected_s < 5.0);
    let limit_s = first_rejected_s + DEFAULT_BARO_REJECTION_TIMEOUT_S + 0.1;
    check!(healthy_until_s < limit_s, "healthy to {healthy_until_s} s");
}

#[test]
fn measures_the_gyro_bias_at_rest() {
    let mut filter = FusionNav::default();
    let mut sensors = SensorModel::new(SensorModelConfig {
        gyro_bias_radps: Vec3::new(0.01, -0.02, 0.015),
        ..SensorModelConfig::noise_free()
    });
    let state = held(&mut filter, &mut sensors, &VehicleState::default(), ALIGN_S);
    assert!(filter.is_aligned());
    let rate_error_radps = state.angular_velocity_radps.norm();
    check!(rate_error_radps < 1e-3, "{rate_error_radps} rad/s");
}

#[test]
fn adds_the_declination_to_the_magnetic_heading() {
    let declination_rad = 0.2;
    let mut filter = FusionNav::new(FusionNavConfig {
        declination_rad,
        ..Default::default()
    });
    // The nose on magnetic north.
    let state = hold(
        &mut filter,
        &ideal_sensors(&VehicleState::default()),
        ALIGN_S,
    );
    check!((state.heading_rad - declination_rad).abs() < 1e-3);
}

#[test]
fn an_unusable_reading_counts_as_a_missing_one() {
    let good = ideal_sensors(&VehicleState::default());
    let nan = Vec3::repeat(f32::NAN);
    let bad = [
        SensorFrame {
            imu: Some(ImuSample {
                gyro_radps: nan,
                ..good.imu.unwrap_or_default()
            }),
            ..good
        },
        SensorFrame {
            baro: Some(BaroSample {
                altitude_m: f32::INFINITY,
            }),
            ..good
        },
        SensorFrame {
            mag: Some(MagSample { field_ut: nan }),
            ..good
        },
    ];
    let missing = [
        SensorFrame { imu: None, ..good },
        SensorFrame { baro: None, ..good },
        SensorFrame { mag: None, ..good },
    ];
    // (good seconds before, bad or missing seconds): from the start through alignment, and
    // once running for longer than the IMU timeout.
    for (before_s, during_s) in [(0.0, ALIGN_S), (ALIGN_S, 3.0 * DEFAULT_IMU_TIMEOUT_S)] {
        for (bad, missing) in bad.iter().zip(&missing) {
            let row = format!("{before_s} s, then {bad:?}");
            let (mut on_bad, mut on_missing) = (FusionNav::default(), FusionNav::default());
            hold(&mut on_bad, &good, before_s);
            hold(&mut on_missing, &good, before_s);
            let on_bad_state = hold_on(&mut on_bad, bad, during_s);
            let on_missing_state = hold_on(&mut on_missing, missing, during_s);
            check!(on_bad.is_aligned() == on_missing.is_aligned(), "{row}");
            check!(on_bad.health() == on_missing.health(), "{row}");
            check!(on_bad_state.attitude == on_missing_state.attitude, "{row}");
            check!(
                on_bad_state.position_m.z == on_missing_state.position_m.z,
                "{row}"
            );
            let rates_nan = |s: &VehicleState| s.angular_velocity_radps.map(f32::is_nan);
            check!(
                rates_nan(&on_bad_state) == rates_nan(&on_missing_state),
                "{row}"
            );
            let state = on_bad.estimate(TICK, &good);
            check!(state.attitude.coords.iter().all(|c| c.is_finite()), "{row}");
        }
    }
}

#[test]
fn keeps_the_turn_of_a_dropped_imu_reading() {
    // Aligned level on the IMU alone, then yawing at 1 rad/s for 1 s.
    let mut filter = FusionNav::default();
    hold(&mut filter, &level_imu_only(), ALIGN_S);
    let rate_radps = 1.0;
    let mut state = VehicleState::default();
    for i in 1..=ticks(1.0) {
        let frame = SensorFrame {
            imu: ideal_sensors(&VehicleState {
                angular_velocity_radps: Vec3::new(0.0, 0.0, rate_radps),
                ..Default::default()
            })
            .imu
            .filter(|_| i % 2 == 0), // every other reading dropped
            ..Default::default()
        };
        state = filter.estimate(TICK, &frame);
    }
    let error_deg = (state.heading_rad - rate_radps).abs().to_degrees();
    check!(error_deg < 0.5, "{error_deg}°");
}

#[test]
fn starts_over_on_an_imu_back_from_a_timeout() {
    // Rolled 30° and turned 90° east.
    let rolled = VehicleState {
        attitude: UnitQuaternion::from_euler_angles(30_f32.to_radians(), 0.0, 90_f32.to_radians()),
        heading_rad: 90_f32.to_radians(),
        ..ROLL_RIGHT_30.expected_state()
    };
    for gap_s in [2.0 * DEFAULT_IMU_TIMEOUT_S, 5.0 * DEFAULT_IMU_TIMEOUT_S] {
        let mut filter = FusionNav::default();
        hold(
            &mut filter,
            &ideal_sensors(&VehicleState::default()),
            ALIGN_S,
        );
        // Turned while the IMU was silent; the barometer and magnetometer read on.
        let unseen = SensorFrame {
            imu: None,
            ..ideal_sensors(&rolled)
        };
        hold_on(&mut filter, &unseen, gap_s);
        check!(filter.health() == EstimatorHealth::default(), "{gap_s} s");

        let state = hold_on(&mut filter, &ideal_sensors(&rolled), 0.1);
        let tilt_deg = tilt_error_deg(&state, &rolled);
        check!(tilt_deg < 1.0, "{gap_s} s: {tilt_deg}° off");
        let heading_deg = heading_error_deg(&state, &rolled);
        check!(heading_deg < 1.0, "{gap_s} s: heading {heading_deg}° off");
        let state = hold_on(&mut filter, &ideal_sensors(&rolled), 30.0);
        check!(filter.health() == NO_HORIZONTAL, "{gap_s} s");
        check!(tilt_error_deg(&state, &rolled) < 1.0, "{gap_s} s");
        check!(heading_error_deg(&state, &rolled) < 1.0, "{gap_s} s");
    }
}

#[test]
fn distrusts_a_tilt_restarted_under_a_push() {
    let still = VehicleState::default();
    // 3 m/s² north, which the accelerometer alone reads as 17° of tilt.
    let pushed = VehicleState {
        acceleration_mps2: Vec3::new(3.0, 0.0, 0.0),
        ..Default::default()
    };
    // (push after the restart in s, most the tilt may be off while trusted in °). Measured
    // 2.1°, 5.7° and 9.6°, first trusted at 20.5 s, 20.5 s and 21.1 s; with fusion-nav's own
    // coarse σ a 17° error was trusted from the first tick, and with a 0.1 m/s velocity σ a 5 s
    // push 15.4° off from 8.5 s (#92). The bands leave 25% over the measured, and 5 s under the
    // first trusted tick.
    for (push_s, band_deg) in [(0.5, 2.6), (2.0, 7.2), (5.0, 12.0)] {
        let mut filter = FusionNav::default();
        hold(&mut filter, &ideal_sensors(&still), ALIGN_S);
        let silent = SensorFrame {
            imu: None,
            ..ideal_sensors(&pushed)
        };
        hold_on(&mut filter, &silent, 2.0 * DEFAULT_IMU_TIMEOUT_S);
        let mut worst_trusted_deg: f32 = 0.0;
        let mut first_trusted_s = None;
        for i in 0..ticks(40.0) {
            let truth = if i < ticks(push_s) { &pushed } else { &still };
            let state = filter.estimate(TICK, &ideal_sensors(truth));
            if filter.health().tilt {
                worst_trusted_deg = worst_trusted_deg.max(tilt_error_deg(&state, truth));
                first_trusted_s.get_or_insert(i as f32 * TICK.as_secs_f32());
            }
        }
        check!(
            worst_trusted_deg < band_deg,
            "{push_s} s push: trusted {worst_trusted_deg}° off"
        );
        // Once, after the σ has settled: not on an early dip under the bar.
        let first_trusted_s = first_trusted_s.unwrap_or(f32::INFINITY);
        check!(
            first_trusted_s > 15.0,
            "{push_s} s push: {first_trusted_s} s"
        );
        check!(filter.health().tilt, "{push_s} s push");
    }
}

#[test]
fn trusts_the_tilt_once_its_validity_holds() {
    // Back from a timeout at rest: the tilt σ crosses the 5° bar about 20 s on, where
    // fusion-nav's validity switches 5 times in 0.4 s (#92).
    let still = ideal_sensors(&VehicleState::default());
    let mut filter = FusionNav::default();
    hold(&mut filter, &still, ALIGN_S);
    let silent = SensorFrame { imu: None, ..still };
    hold_on(&mut filter, &silent, 2.0 * DEFAULT_IMU_TIMEOUT_S);
    let mut switches = 0;
    let mut trusted = filter.health().tilt;
    for _ in 0..ticks(40.0) {
        filter.estimate(TICK, &still);
        if filter.health().tilt != trusted {
            switches += 1;
            trusted = !trusted;
        }
    }
    check!(switches == 1);
    check!(trusted);
}

#[test]
fn knows_no_heading_after_a_restart_without_a_magnetometer() {
    let mut filter = FusionNav::default();
    hold(&mut filter, &level_imu_only(), ALIGN_S);
    hold_on(
        &mut filter,
        &SensorFrame::default(),
        2.0 * DEFAULT_IMU_TIMEOUT_S,
    );
    hold_on(&mut filter, &level_imu_only(), 30.0);
    check!(filter.health().tilt);
    check!(!filter.health().heading);
}

#[test]
fn keeps_the_height_through_a_restart() {
    let mut filter = FusionNav::default();
    hold(
        &mut filter,
        &ideal_sensors(&VehicleState::default()),
        ALIGN_S,
    );
    // 50 m up when the IMU comes back from a timeout.
    let up = VehicleState {
        position_m: Vec3::new(0.0, 0.0, 50.0),
        ..Default::default()
    };
    let silent = SensorFrame {
        imu: None,
        ..ideal_sensors(&up)
    };
    hold_on(&mut filter, &silent, 2.0 * DEFAULT_IMU_TIMEOUT_S);
    let state = filter.estimate(TICK, &ideal_sensors(&up));
    check!(
        (state.position_m.z - 50.0).abs() < 0.1,
        "{} m",
        state.position_m.z
    );
    let state = hold_on(&mut filter, &ideal_sensors(&up), 10.0);
    check!(
        (state.position_m.z - 50.0).abs() < 0.1,
        "{} m",
        state.position_m.z
    );
    check!(filter.health().vertical);
}

#[test]
fn trusts_nothing_once_the_imu_stops() {
    let mut filter = FusionNav::default();
    hold(&mut filter, &level_imu_only(), ALIGN_S);
    assert!(filter.health().tilt);
    hold_on(
        &mut filter,
        &SensorFrame::default(),
        DEFAULT_IMU_TIMEOUT_S - 0.02,
    );
    check!(filter.health().tilt);
    let state = hold_on(&mut filter, &SensorFrame::default(), 0.04);
    check!(filter.health() == EstimatorHealth::default());
    check!(state.angular_velocity_radps.iter().all(|r| r.is_nan()));
    check!(state.acceleration_mps2.iter().all(|a| a.is_nan()));
}

#[test]
fn trusts_the_height_while_the_barometer_reports() {
    let mut filter = FusionNav::default();
    let frame = ideal_sensors(&VehicleState::default());
    hold(&mut filter, &frame, ALIGN_S);
    assert!(filter.health().vertical);
    let no_baro = SensorFrame {
        baro: None,
        ..frame
    };
    hold_on(&mut filter, &no_baro, DEFAULT_AIDING_TIMEOUT_S - 0.1);
    check!(filter.health().vertical);
    hold_on(&mut filter, &no_baro, 0.2);
    check!(!filter.health().vertical);
    hold_on(&mut filter, &frame, 0.1);
    check!(filter.health().vertical);
}

#[test]
fn without_a_magnetometer_or_barometer_has_tilt_alone() {
    let mut filter = FusionNav::default();
    let state = hold(&mut filter, &level_imu_only(), ALIGN_S);
    let tilt_only = EstimatorHealth {
        tilt: true,
        ..Default::default()
    };
    check!(filter.health() == tilt_only);
    check!(state.position_m.z.is_nan()); // no barometer to measure altitude from
}

#[test]
fn rejects_an_invalid_config() {
    let default = FusionNavConfig::default();
    let bad_filter = Config {
        max_predict_dt: Seconds::from_secs(-1.0),
        ..Default::default()
    };
    for (config, field) in [
        (
            FusionNavConfig {
                filter: bad_filter,
                ..default
            },
            "filter",
        ),
        (
            FusionNavConfig {
                baro_noise_m: 0.0,
                ..default
            },
            "baro_noise_m",
        ),
        (
            FusionNavConfig {
                heading_noise_rad: f32::NAN,
                ..default
            },
            "heading_noise_rad",
        ),
        (
            FusionNavConfig {
                declination_rad: f32::INFINITY,
                ..default
            },
            "declination_rad",
        ),
        (
            FusionNavConfig {
                imu_timeout_s: 0.0,
                ..default
            },
            "imu_timeout_s",
        ),
        (
            FusionNavConfig {
                imu_timeout_s: 0.2, // past the filter's max_predict_dt, 0.1 s
                ..default
            },
            "imu_timeout_s",
        ),
        (
            FusionNavConfig {
                baro_timeout_s: -1.0,
                ..default
            },
            "baro_timeout_s",
        ),
        (
            FusionNavConfig {
                restart_tilt_sigma_rad: 0.0,
                ..default
            },
            "restart_tilt_sigma_rad",
        ),
        (
            FusionNavConfig {
                restart_velocity_sigma_mps: f32::NAN,
                ..default
            },
            "restart_velocity_sigma_mps",
        ),
        (
            FusionNavConfig {
                tilt_hold_s: 0.0,
                ..default
            },
            "tilt_hold_s",
        ),
        (
            FusionNavConfig {
                window_baro_spread_m: 0.0,
                ..default
            },
            "window_baro_spread_m",
        ),
        (
            FusionNavConfig {
                baro_rejection_timeout_s: -1.0,
                ..default
            },
            "baro_rejection_timeout_s",
        ),
    ] {
        check!(config.validate().map_err(|e| e.field) == Err(field));
    }
    check!(default.validate().is_ok());
}

#[test]
#[should_panic(expected = "invalid FusionNavConfig")]
fn panics_on_an_invalid_config() {
    FusionNav::new(FusionNavConfig {
        baro_noise_m: -1.0,
        ..Default::default()
    });
}
