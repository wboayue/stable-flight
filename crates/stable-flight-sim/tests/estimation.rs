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
    AltitudeHoldCommand, Command, Commander, ControlInput, FlightLoop, FlightRegime, FlyOn, Sensed,
    Vec2, Vec3, VehicleState, WaypointCommand, wrap_angle,
};
use stable_flight_sim::{SimCopter, airframes};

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
    let mut flight_loop = FlightLoop::new(
        commander,
        Sensed::new(
            plant.vehicle(),
            SensorModel::new(sensors),
            ComplementaryFilter::default(),
            FlyOn::Estimate,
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
