//! The copter flown on the reference estimator (`ComplementaryFilter`) instead of the true
//! state, from the readings ideal sensors would take on the simulated vehicle.

mod common;

use std::time::Duration;

use assert2::check;
use stable_flight::estimation::complementary::ComplementaryFilter;
use stable_flight::estimation::{Estimator, EstimatorHealth};
use stable_flight::guidance::copter::CopterGuidance;
use stable_flight::mixers::TableMixer;
use stable_flight::nalgebra::UnitQuaternion;
use stable_flight::stabilizers::copter::CopterStabilizer;
use stable_flight::testing::ideal_sensors;
use stable_flight::{
    Actuator, ActuatorCommand, AltitudeHoldCommand, Command, Commander, ControlInput, FlightLoop,
    StateSource, Vec2, Vec3, VehicleState, WaypointCommand,
};
use stable_flight_sim::{SimCopter, airframes};

use common::{Plant, fly};

/// Ticks between barometer and magnetometer readings: 50 Hz under the 250 Hz loop.
const SLOW_SENSOR_TICKS: u32 = 5;

/// A simulated copter whose loop sees the filter's estimate. The state and the sensors come
/// from the one simulator, so the two can't be the halves of a `ComposedVehicle`.
struct SensedCopter {
    sim: SimCopter,
    filter: ComplementaryFilter,
    ticks: u32,
    truth: VehicleState,
}

impl SensedCopter {
    fn new(sim: SimCopter) -> Self {
        SensedCopter {
            sim,
            filter: ComplementaryFilter::default(),
            ticks: 0,
            truth: VehicleState::default(),
        }
    }
}

impl StateSource for SensedCopter {
    fn state(&mut self, dt: Duration) -> VehicleState {
        self.truth = self.sim.state(dt);
        let mut frame = ideal_sensors(&self.truth);
        if !self.ticks.is_multiple_of(SLOW_SENSOR_TICKS) {
            frame.baro = None;
            frame.mag = None;
        }
        self.ticks += 1;
        self.filter.estimate(dt, &frame)
    }
}

impl Actuator for SensedCopter {
    fn actuate(&mut self, command: &ActuatorCommand) {
        self.sim.actuate(command);
    }
}

/// Climbs for 4 s on altitude hold, then flies what `then` says at each second.
struct ClimbThen<F> {
    elapsed_s: f32,
    then: F,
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

type SensedLoop<F> =
    FlightLoop<ClimbThen<F>, SensedCopter, CopterGuidance, CopterStabilizer, TableMixer<4>, ()>;

fn sensed_loop<F: FnMut(f32) -> ControlInput>(then: F) -> SensedLoop<F> {
    let plant = Plant::clean(airframes::quad_x());
    let mut flight_loop = FlightLoop::new(
        ClimbThen {
            elapsed_s: 0.0,
            then,
        },
        SensedCopter::new(plant.vehicle()),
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

#[test]
fn altitude_hold_flies_on_the_estimate_through_stick_pushes() {
    /// Worst tilt error, in degrees: measured 6.7° (#241), a third over. It comes from the
    /// pushes, which an accelerometer reads as tilt.
    const TILT_ERROR_DEG: f32 = 9.0;
    /// Worst height error, in m: measured 0.20 m (#241), half over.
    const HEIGHT_ERROR_M: f32 = 0.3;
    /// Speed left at the end, in m/s: measured 0.07 m/s (#241), most of it the drift the pushes
    /// leave, which nothing measures.
    const END_SPEED_MPS: f32 = 0.15;

    // Half stick each way on roll, then on pitch, then a turn, hovering between.
    let mut flight_loop = sensed_loop(|t| {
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
    });

    let (mut tilt_deg, mut height_m, mut flown_deg) = (0.0_f32, 0.0_f32, 0.0_f32);
    fly(&mut flight_loop, 60.0, |flight_loop, _| {
        let truth = &flight_loop.vehicle().truth;
        let estimate = flight_loop.state();
        tilt_deg = tilt_deg.max(tilt_between_deg(&estimate.attitude, &truth.attitude));
        height_m = height_m.max((estimate.position_m.z - truth.position_m.z).abs());
        flown_deg = flown_deg.max(tilt_between_deg(
            &truth.attitude,
            &UnitQuaternion::identity(),
        ));
    });

    check!(flown_deg > 15.0, "the pushes should have tilted it");
    check!(tilt_deg < TILT_ERROR_DEG, "{tilt_deg}°");
    check!(height_m < HEIGHT_ERROR_M, "{height_m} m");
    let truth = &flight_loop.vehicle().truth;
    check!(truth.position_m.z > 5.0);
    check!(
        truth.velocity_mps.norm() < END_SPEED_MPS,
        "{}",
        truth.velocity_mps
    );
}

#[test]
fn a_waypoint_with_no_position_to_fly_by_is_hovered_level() {
    /// Worst tilt, in degrees, and distance from 8 m over the start at the end, in m: both
    /// measured 0 in still air (#241). Flown on a position of 0 they are 39° and 578 m.
    const TILT_DEG: f32 = 0.5;
    const OFF_M: f32 = 0.1;

    let mut flight_loop = sensed_loop(|_| {
        ControlInput::Waypoint(WaypointCommand {
            position_m: Vec2::new(10.0, 0.0),
            altitude_m: 8.0,
            ..Default::default()
        })
    });
    let mut tilt_deg = 0.0_f32;
    fly(&mut flight_loop, 40.0, |flight_loop, _| {
        let truth = &flight_loop.vehicle().truth;
        tilt_deg = tilt_deg.max(tilt_between_deg(
            &truth.attitude,
            &UnitQuaternion::identity(),
        ));
    });

    let vehicle = flight_loop.vehicle();
    check!(tilt_deg < TILT_DEG);
    check!((vehicle.truth.position_m - Vec3::new(0.0, 0.0, 8.0)).norm() < OFF_M);
    let everything_but_horizontal = EstimatorHealth {
        tilt: true,
        heading: true,
        vertical: true,
        horizontal: false,
    };
    check!(vehicle.filter.health() == everything_but_horizontal);
}
