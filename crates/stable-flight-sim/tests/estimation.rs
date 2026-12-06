//! The copter flown on the reference estimator (`ComplementaryFilter`) instead of the true
//! state, from readings synthesized on the simulated vehicle (`Sensed`).

mod common;

use assert2::check;
use stable_flight::commanders::{
    FailsafeCommander, FailsafeConfig, HoldCommander, LinkedCommander,
};
use stable_flight::estimation::complementary::ComplementaryFilter;
use stable_flight::estimation::synthetic::{SensorModel, SensorModelConfig};
use stable_flight::estimation::{Estimator, EstimatorHealth};
use stable_flight::guidance::copter::CopterGuidance;
use stable_flight::mixers::TableMixer;
use stable_flight::nalgebra::UnitQuaternion;
use stable_flight::stabilizers::copter::CopterStabilizer;
use stable_flight::{
    AltitudeHoldCommand, Command, Commander, ControlInput, FlightLoop, FlightRegime, FlyOn,
    LandCommand, Sensed, Setpoint, Vec2, Vec3, VehicleState, WaypointCommand, wrap_angle,
};
use stable_flight_sim::{SimCopter, Wind, airframes};

use common::{Plant, fly};

/// Climbs for 4 s on altitude hold, then flies what `then` says at each second.
struct ClimbThen<F> {
    elapsed_s: f32,
    then: F,
}

impl<F> ClimbThen<F> {
    fn new(then: F) -> Self {
        Self {
            elapsed_s: 0.0,
            then,
        }
    }
}

impl<F: FnMut(f32) -> ControlInput> Commander for ClimbThen<F> {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        Command::armed(if self.elapsed_s < 4.0 {
            ControlInput::AltitudeHold(AltitudeHoldCommand {
                climb: 1.0,
                ..Default::default()
            })
        } else {
            (self.then)(self.elapsed_s)
        })
    }
}

type SensedLoop<C> = FlightLoop<
    C,
    Sensed<SimCopter, ComplementaryFilter>,
    CopterGuidance,
    CopterStabilizer,
    TableMixer<4>,
    (),
>;

/// `plant` on the ground, flown by `commander` on the estimate from `sensors`, primed.
fn sensed_loop<C: Commander>(
    plant: &Plant,
    sensors: SensorModelConfig,
    commander: C,
) -> SensedLoop<C> {
    sensed_loop_on(plant, sensors, commander, FlyOn::Estimate)
}

/// [`sensed_loop`], flown on `fly_on`: the estimate, or the true state with the estimator
/// beside it.
fn sensed_loop_on<C: Commander>(
    plant: &Plant,
    sensors: SensorModelConfig,
    commander: C,
    fly_on: FlyOn,
) -> SensedLoop<C> {
    let mut flight_loop = FlightLoop::new(
        commander,
        Sensed::new(
            plant.vehicle(),
            SensorModel::new(sensors),
            ComplementaryFilter::default(),
            fly_on,
        ),
        CopterGuidance::new(plant.airframe.guidance),
        CopterStabilizer::new(plant.airframe.stabilizer),
        plant.airframe.mixer,
        (),
    );
    flight_loop.prime();
    flight_loop
}

/// Angle between the down axes of two attitudes, in degrees.
fn tilt_between_deg(a: &UnitQuaternion<f32>, b: &UnitQuaternion<f32>) -> f32 {
    let down = Vec3::new(0.0, 0.0, 1.0);
    (a.inverse() * down)
        .angle(&(b.inverse() * down))
        .to_degrees()
}

/// Half stick each way on roll, then on pitch, then a turn, hovering between, on altitude hold.
fn stick_pushes(t: f32) -> ControlInput {
    let (roll, pitch, yaw) = match t {
        12.0..14.0 => (0.5, 0.0, 0.0),
        14.0..16.0 => (-0.5, 0.0, 0.0),
        20.0..22.0 => (0.0, -0.5, 0.0),
        22.0..24.0 => (0.0, 0.5, 0.0),
        30.0..33.0 => (0.0, 0.0, 0.5),
        _ => (0.0, 0.0, 0.0),
    };
    ControlInput::AltitudeHold(AltitudeHoldCommand {
        roll,
        pitch,
        yaw,
        climb: 0.0,
    })
}

/// The estimate's worst errors over a flight, and how it ended.
#[derive(Debug)]
struct Flown {
    tilt_error_deg: f32,
    heading_error_deg: f32,
    height_error_m: f32,
    /// The most the vehicle truly tilted.
    tilt_deg: f32,
    end_speed_mps: f32,
    end_height_m: f32,
}

/// A minute of [`stick_pushes`] on `plant`, flown on the estimate from `sensors`.
fn fly_stick_pushes(plant: &Plant, sensors: SensorModelConfig) -> Flown {
    let mut flight_loop = sensed_loop(plant, sensors, ClimbThen::new(stick_pushes));
    let mut flown = Flown {
        tilt_error_deg: 0.0,
        heading_error_deg: 0.0,
        height_error_m: 0.0,
        tilt_deg: 0.0,
        end_speed_mps: 0.0,
        end_height_m: 0.0,
    };
    fly(&mut flight_loop, 60.0, |flight_loop, _| {
        let truth = flight_loop.vehicle().truth();
        let estimate = flight_loop.state();
        let tilt_error_deg = tilt_between_deg(&estimate.attitude, &truth.attitude);
        let heading_error_rad = wrap_angle(estimate.heading_rad - truth.heading_rad);
        let height_error_m = estimate.position_m.z - truth.position_m.z;
        let tilt_deg = tilt_between_deg(&truth.attitude, &UnitQuaternion::identity());
        flown.tilt_error_deg = flown.tilt_error_deg.max(tilt_error_deg);
        flown.heading_error_deg = flown
            .heading_error_deg
            .max(heading_error_rad.abs().to_degrees());
        flown.height_error_m = flown.height_error_m.max(height_error_m.abs());
        flown.tilt_deg = flown.tilt_deg.max(tilt_deg);
    });
    let truth = flight_loop.vehicle().truth();
    flown.end_speed_mps = truth.velocity_mps.norm();
    flown.end_height_m = truth.position_m.z;
    flown
}

#[test]
fn altitude_hold_flies_on_the_estimate_through_stick_pushes() {
    /// The most each error may be: the worst measured over seeds 0–19 (#79), a third over.
    struct Bands {
        /// Most of it from the pushes, which an accelerometer reads as tilt.
        tilt_error_deg: f32,
        /// With noise, the first magnetometer reading's, which the heading starts from.
        heading_error_deg: f32,
        height_error_m: f32,
        /// The drift the pushes leave, and an accelerometer bias, which nothing measures.
        end_speed_mps: f32,
    }
    let noise_free = [SensorModelConfig::noise_free()];
    // Among them the worst of the 20 for heading (8), height (10), and tilt and speed (19).
    let noisy = [0, 8, 10, 19].map(|seed| SensorModelConfig {
        seed,
        ..Default::default()
    });
    let rows: [(&str, f32, &[SensorModelConfig], Bands); 3] = [
        (
            "noise-free",
            1.0,
            &noise_free,
            // Measured 6.7°, 7.4°, 0.20 m, 0.07 m/s.
            Bands {
                tilt_error_deg: 9.0,
                heading_error_deg: 10.0,
                height_error_m: 0.27,
                end_speed_mps: 0.1,
            },
        ),
        (
            "noisy",
            1.0,
            &noisy,
            // Measured 7.3°, 16.6°, 0.25 m, 0.36 m/s.
            Bands {
                tilt_error_deg: 9.8,
                heading_error_deg: 22.0,
                height_error_m: 0.33,
                end_speed_mps: 0.48,
            },
        ),
        (
            // RealFlight at 223 Hz under the 250 Hz loop.
            "noisy, physics 12% ahead of the ticks",
            1.12,
            &noisy,
            // Measured 9.2°, 16.6°, 0.27 m, 0.33 m/s.
            Bands {
                tilt_error_deg: 12.3,
                heading_error_deg: 22.0,
                height_error_m: 0.36,
                end_speed_mps: 0.44,
            },
        ),
    ];
    for (name, time_scale, sensors, bands) in rows {
        let mut plant = Plant::clean(airframes::quad_x());
        plant.perturbations.time_scale = time_scale;
        for &config in sensors {
            let flown = fly_stick_pushes(&plant, config);
            let row = format!("{name}, seed {}: {flown:?}", config.seed);
            check!(flown.tilt_deg > 15.0, "the pushes should tilt it; {row}");
            check!(flown.tilt_error_deg < bands.tilt_error_deg, "{row}");
            check!(flown.heading_error_deg < bands.heading_error_deg, "{row}");
            check!(flown.height_error_m < bands.height_error_m, "{row}");
            check!(flown.end_speed_mps < bands.end_speed_mps, "{row}");
            check!(flown.end_height_m > 5.0, "{row}");
        }
    }
}

#[test]
fn a_waypoint_with_no_position_to_fly_by_is_hovered_level() {
    /// Worst tilt, in degrees, and distance from 8 m over the start at the end, in m: both
    /// measured 0 in still air (#241). Flown on a position of 0 they are 39° and 578 m.
    const TILT_DEG: f32 = 0.5;
    const OFF_M: f32 = 0.1;

    let plant = Plant::clean(airframes::quad_x());
    let mut flight_loop = sensed_loop(
        &plant,
        SensorModelConfig::noise_free(),
        ClimbThen::new(|_| {
            ControlInput::Waypoint(WaypointCommand {
                position_m: Vec2::new(10.0, 0.0),
                altitude_m: 8.0,
                ..Default::default()
            })
        }),
    );
    let mut tilt_deg = 0.0_f32;
    fly(&mut flight_loop, 40.0, |flight_loop, _| {
        let truth = flight_loop.vehicle().truth();
        tilt_deg = tilt_deg.max(tilt_between_deg(
            &truth.attitude,
            &UnitQuaternion::identity(),
        ));
    });

    let vehicle = flight_loop.vehicle();
    check!(tilt_deg < TILT_DEG);
    check!((vehicle.truth().position_m - Vec3::new(0.0, 0.0, 8.0)).norm() < OFF_M);
    let everything_but_horizontal = EstimatorHealth {
        tilt: true,
        heading: true,
        vertical: true,
        horizontal: false,
    };
    check!(vehicle.estimator().health() == everything_but_horizontal);
}

/// A link that arms, climbs, and hovers on altitude hold, flies `stick` for its last 2 s, and goes
/// quiet.
struct LostLink {
    elapsed_s: f32,
    stick: f32,
    requested_arm: bool,
    armed: bool,
}

impl LostLink {
    /// When it arms, once the failsafe has taken the link up, and how long it climbs, in s.
    const ARM_S: f32 = 2.0;
    const CLIMB_S: f32 = 4.0;
    /// When it was last heard, in s.
    const LAST_HEARD_S: f32 = 14.0;

    fn new(stick: f32) -> Self {
        Self {
            elapsed_s: 0.0,
            stick,
            requested_arm: false,
            armed: false,
        }
    }
}

impl Commander for LostLink {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        if self.elapsed_s >= Self::ARM_S && !self.requested_arm {
            self.requested_arm = true;
            self.armed = true;
        }
        let climb = if self.elapsed_s < Self::ARM_S + Self::CLIMB_S {
            1.0
        } else if self.elapsed_s > Self::LAST_HEARD_S - 2.0 {
            self.stick
        } else {
            0.0
        };
        Command::new(
            self.armed,
            ControlInput::AltitudeHold(AltitudeHoldCommand {
                climb,
                ..Default::default()
            }),
        )
    }
}

impl LinkedCommander for LostLink {
    fn since_update_s(&self) -> Option<f32> {
        Some((self.elapsed_s - Self::LAST_HEARD_S).max(0.0))
    }

    fn sync_arm(&mut self, armed: bool) {
        self.armed = armed;
    }

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

#[test]
fn a_lost_link_holds_the_height_without_a_position() {
    /// The furthest the height may go from where the hold took over, in m, over 30 s: a third
    /// over the worst measured here, 0.071 m from a hover and 1.57 m from a full climb, which is
    /// the braking (#715).
    const FROM_HOVER_M: f32 = 0.1;
    const FROM_CLIMB_M: f32 = 2.1;

    let failsafe = FailsafeConfig::default();
    let engaged_s = LostLink::LAST_HEARD_S + failsafe.timeout_s;
    for (stick, band_m) in [(0.0, FROM_HOVER_M), (1.0, FROM_CLIMB_M)] {
        // Motors 10% weak, as tuned, and 10% strong: hover thrust alone sinks or climbs.
        for thrust in [0.9, 1.0, 1.1] {
            for seed in [0, 10] {
                let mut plant = Plant::clean(airframes::quad_x());
                plant.perturbations.motor_thrust_scale = [thrust; 8];
                let sensors = SensorModelConfig {
                    seed,
                    ..Default::default()
                };
                let commander = FailsafeCommander::new(
                    LostLink::new(stick),
                    HoldCommander::default(),
                    failsafe,
                )
                .expect("valid config");
                let mut flight_loop = sensed_loop(&plant, sensors, commander);
                let mut held_m = 0.0;
                let mut off_m = 0.0_f32;
                fly(&mut flight_loop, engaged_s + 30.0, |flight_loop, t| {
                    let height_m = flight_loop.vehicle().truth().position_m.z;
                    if t <= engaged_s {
                        held_m = height_m;
                    } else {
                        off_m = off_m.max((height_m - held_m).abs());
                    }
                });
                let row = format!("stick {stick}, thrust {thrust}, seed {seed}");
                check!(held_m > 5.0, "{row}: should be flying");
                check!(off_m < band_m, "{row}: left {held_m:.1} m by {off_m:.3} m");
            }
        }
    }
}

/// A link that arms, climbs on altitude hold, hovers, then lands at `position_m`.
struct LandsAt {
    position_m: Vec2,
    elapsed_s: f32,
    requested_arm: bool,
    armed: bool,
}

impl LandsAt {
    /// When it arms, once the failsafe has taken the link up, stops climbing, and lands, in s.
    const ARM_S: f32 = 2.0;
    const CLIMB_END_S: f32 = 6.0;
    const LAND_S: f32 = 10.0;
}

impl Commander for LandsAt {
    fn next_command(&mut self, dt: f32, _state: &VehicleState) -> Command {
        self.elapsed_s += dt;
        if self.elapsed_s >= Self::ARM_S && !self.requested_arm {
            self.requested_arm = true;
            self.armed = true;
        }
        let input = if self.elapsed_s < Self::LAND_S {
            let climb = if self.elapsed_s < Self::CLIMB_END_S {
                1.0
            } else {
                0.0
            };
            ControlInput::AltitudeHold(AltitudeHoldCommand {
                climb,
                ..Default::default()
            })
        } else {
            ControlInput::Land(LandCommand {
                position_m: self.position_m,
            })
        };
        Command::new(self.armed, input)
    }
}

impl LinkedCommander for LandsAt {
    fn since_update_s(&self) -> Option<f32> {
        Some(0.0)
    }

    fn sync_arm(&mut self, armed: bool) {
        self.armed = armed;
    }

    fn sync_regime(&mut self, _regime: FlightRegime) {}
}

#[test]
fn a_land_with_no_position_descends_level_and_disarms() {
    /// Mean sink from 4 m to 1 m, in m/s: PX4's `MPC_LAND_SPEED` (0.7), the land speed copter
    /// guidance defaults to, ± 0.1. Measured 0.700–0.712 (#421).
    const LAND_SPEED_MPS: f32 = 0.7;
    const SINK_BAND_MPS: f32 = 0.1;
    /// Longest from touchdown to disarm, in s: PX4's land detector waits 1 s
    /// (`MulticopterLandDetector::_update_topics`, near the ground) and ArduPilot's
    /// `LAND_DETECTOR_TRIGGER_SEC` 1 s; measured 1.04 s here, so 0.46 s of margin (#421).
    const DISARM_WITHIN_S: f32 = 1.5;
    /// Change in the estimated heading from the land's start to the disarm, in degrees: guidance
    /// holds it, as PX4's `FlightTaskDescend` keeps its heading. About twice the most measured,
    /// 0.54°; the true heading turns 1.7–3.4° more with the estimate's heading drift (#421).
    const HEADING_DEG: f32 = 1.0;
    /// True height under which the vehicle is on the ground, in m: it rests at 0.00 on the sim's
    /// ground, so 3 cm is contact settling, not a hop off it.
    const ON_GROUND_M: f32 = 0.03;

    for (name, airframe) in [
        ("quad_x", airframes::quad_x()),
        ("heavy_quad", airframes::heavy_quad()),
    ] {
        // On the estimate, with no horizontal position: NaN, and 10 m north, which it can't fly
        // to and ignores. On the truth, with a position: NaN, no position to hold, in a 3 m/s
        // crosswind that carries it off the spot it climbed from.
        let nan = Vec2::repeat(f32::NAN);
        let crosswind_mps = Vec3::new(0.0, 3.0, 0.0);
        for (fly_on, land_m, wind_mps) in [
            (FlyOn::Estimate, nan, Vec3::zeros()),
            (FlyOn::Estimate, Vec2::new(10.0, 0.0), Vec3::zeros()),
            (FlyOn::Truth, nan, crosswind_mps),
        ] {
            // Motors 10% weak, as tuned, and 10% strong: hover thrust alone sinks or climbs.
            for thrust in [0.9, 1.0, 1.1] {
                for seed in [0, 10] {
                    let wind = Wind {
                        steady_mps: wind_mps,
                        gust: None,
                    };
                    let mut plant = Plant::in_wind(airframe, wind);
                    plant.perturbations.motor_thrust_scale = [thrust; 8];
                    let sensors = SensorModelConfig {
                        seed,
                        ..Default::default()
                    };
                    let commander = FailsafeCommander::new(
                        LandsAt {
                            position_m: land_m,
                            elapsed_s: 0.0,
                            requested_arm: false,
                            armed: false,
                        },
                        HoldCommander::default(),
                        FailsafeConfig::default(),
                    )
                    .expect("valid config");
                    let mut flight_loop = sensed_loop_on(&plant, sensors, commander, fly_on);
                    let mut below_4_m_s = None;
                    let mut below_1_m_s = None;
                    let mut touchdown_s = None;
                    let mut disarm = None;
                    let mut land_heading_rad = f32::NAN;
                    let mut level = true;
                    fly(&mut flight_loop, 60.0, |flight_loop, t| {
                        let truth = flight_loop.vehicle().truth();
                        let height_m = truth.position_m.z;
                        if t < LandsAt::LAND_S {
                            land_heading_rad = flight_loop.state().heading_rad;
                            return;
                        }
                        if let (None, Setpoint::Attitude(setpoint)) =
                            (disarm, flight_loop.setpoint())
                        {
                            // `==` is false for NaN: a NaN tilt isn't level.
                            level &= setpoint.roll_rad == 0.0 && setpoint.pitch_rad == 0.0;
                        }
                        if height_m < 4.0 {
                            below_4_m_s.get_or_insert(t);
                        }
                        if height_m < 1.0 {
                            below_1_m_s.get_or_insert(t);
                        }
                        if height_m < ON_GROUND_M {
                            touchdown_s.get_or_insert(t);
                        }
                        if disarm.is_none() && !flight_loop.armed() {
                            disarm = Some((t, height_m, flight_loop.state().heading_rad));
                        }
                    });
                    let row = format!(
                        "{name} on {fly_on:?}, land at ({}, {}), thrust {thrust}, seed {seed}",
                        land_m.x, land_m.y
                    );
                    let (
                        Some(from_s),
                        Some(to_s),
                        Some(touchdown_s),
                        Some((disarm_s, disarm_m, heading_rad)),
                    ) = (below_4_m_s, below_1_m_s, touchdown_s, disarm)
                    else {
                        panic!("{row}: should descend through 4 and 1 m, touch down, and disarm");
                    };
                    let sink_mps = 3.0 / (to_s - from_s);
                    let turned_deg = wrap_angle(heading_rad - land_heading_rad)
                        .abs()
                        .to_degrees();
                    check!(
                        (sink_mps - LAND_SPEED_MPS).abs() < SINK_BAND_MPS,
                        "{row}: sank at {sink_mps:.2} m/s"
                    );
                    check!(level, "{row}: asked for a tilt");
                    check!(disarm_m < ON_GROUND_M, "{row}: disarmed {disarm_m:.2} m up");
                    check!(
                        disarm_s - touchdown_s < DISARM_WITHIN_S,
                        "{row}: disarmed {:.2} s after touchdown",
                        disarm_s - touchdown_s
                    );
                    check!(turned_deg < HEADING_DEG, "{row}: turned {turned_deg:.1}°");
                }
            }
        }
    }
}
