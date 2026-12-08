//! Checks simulator captures against the `VehicleState` frame contract, offline.
//!
//! Reads a capture (RealFlight: `capture-state-realflight` or `channel-sweep-realflight`;
//! X-Plane, `--sim xplane`: `capture-state-xplane`), converts each sample with the backend's
//! `vehicle_state` (RealFlight with the model's body rotation, `--pitch-deg`; X-Plane through
//! its `LocalOrigin`), and reports, binned by |pitch|:
//!
//! - **Body rates:** `angular_velocity_radps` against the body rate implied by the quaternions
//!   around it, and against the Euler-angle rates. Body rates match the first; if the backend
//!   reported Euler rates, they'd match the second, which differs once pitched.
//! - **Gravity at rest:** on the ground and still, RealFlight's body specific force against the
//!   attitude's "up" (`attitude⁻¹ · (0, 0, −g)` NED, in FRD).
//! - **Velocity:** `velocity_mps` against the change of `position_m` around it; a swapped or
//!   negated axis shows as an error near the speed flown.
//! - **Vertical drift:** over the whole capture, and split at its highest altitude (a climb,
//!   then a descent, for a flight that lands where it took off), the change of altitude
//!   (`position_m.z`) against vertical speed (`velocity_mps.z`) integrated over simulator time,
//!   and the worst 5 s window's altitude rate against its mean vertical speed. The two agree when vertical
//!   speed is altitude's rate; a scaled or biased vertical speed drifts apart over a flight,
//!   which the per-sample velocity check is too noisy to show. X-Plane also shows the change
//!   of `local_y` (height above the local origin's tangent plane, which `local_vy` is the rate
//!   of), and, for a capture with `wall_s`, the same integral and window over the host's clock
//!   with the simulator seconds per wall second at the slowest and fastest 5 s.
//! - **RealFlight's Euler angles** (RealFlight only) against the quaternion's, both in RealFlight's frame (before
//!   the body rotation) and binned by RealFlight's pitch: they agree away from ±90° pitch and
//!   fall apart near it.
//!
//! ```text
//! cargo run --bin check_frames -- realflight-sweep.csv
//! cargo run --bin check_frames -- --pitch-deg 90 explora.csv  # eXplora: hover-level → nose up
//! cargo run --bin check_frames -- --sim xplane xplane-capture.csv
//! ```

use std::f32::consts::PI;
use std::fs::File;
use std::io::BufReader;
use std::path::PathBuf;

use clap::{Parser, ValueEnum};

use stable_flight::nalgebra::UnitQuaternion;
use stable_flight::{GRAVITY, Vec3, VehicleState, euler_angles, wrap_angle};
use stable_flight_sitl_realflight::capture::{CapturedExchange, read_capture};
use stable_flight_sitl_realflight::vehicle_state;
use stable_flight_sitl_xplane::{LocalOrigin, XPlaneSample};

/// Longest gap between samples used for a rate, in s: longer ones are stalls.
const MAX_GAP_S: f32 = 0.05;
/// Body rate below which a grounded sample counts as still, in rad/s.
const STILL_RADPS: f32 = 0.05;
/// Span of the vertical drift's sliding windows, in s.
const DRIFT_WINDOW_S: f32 = 5.0;
/// |pitch| bin edges, in degrees.
const PITCH_BINS_DEG: [f32; 4] = [0.0, 60.0, 80.0, 90.01];

/// Which simulator wrote the capture.
#[derive(Clone, Copy, ValueEnum)]
enum Sim {
    Realflight,
    Xplane,
}

/// Check a simulator capture against the frame contract.
#[derive(Parser)]
struct Args {
    /// The capture CSV.
    capture: PathBuf,
    /// The simulator that wrote it.
    #[arg(long, value_enum, default_value_t = Sim::Realflight)]
    sim: Sim,
    /// RealFlight only: the model's body rotation as a pitch, in degrees: the vehicle's pitch
    /// when RealFlight reads level (90 for the eXplora VTOL, whose RealFlight frame is
    /// hover-level).
    #[arg(long, default_value_t = 0.0, allow_negative_numbers = true)]
    pitch_deg: f32,
}

/// One converted sample.
struct Sample {
    t_s: f32,
    state: VehicleState,
    /// RealFlight only: RealFlight's Euler angles in the frame contract's convention (roll,
    /// pitch, heading), and the quaternion's in RealFlight's body frame (before the body
    /// rotation).
    realflight_euler: Option<RealFlightEuler>,
    /// On the ground.
    grounded: bool,
    /// X-Plane only: height above the local origin's tangent plane (`local_y`), m.
    local_up_m: Option<f32>,
    /// X-Plane only: the host's clock when the sample arrived (`wall_s`), s; `None` for a
    /// capture without the column.
    wall_s: Option<f32>,
    /// Body specific force (FRD, m/s²): RealFlight's as reported, turned by the body rotation;
    /// X-Plane's recovered from the converted state.
    specific_force: Vec3,
}

/// RealFlight's own Euler angles and the quaternion's, both in RealFlight's body frame.
struct RealFlightEuler {
    reported: Vec3,
    from_quaternion: Vec3,
}

fn sample(exchange: &CapturedExchange, body_rotation: &UnitQuaternion<f32>) -> Sample {
    let s = &exchange.state;
    let state = vehicle_state(s, body_rotation);
    let unrotated = vehicle_state(s, &UnitQuaternion::identity());
    let f = s.acceleration_body_mps2;
    Sample {
        t_s: s.current_physics_time_s,

        realflight_euler: Some(RealFlightEuler {
            reported: Vec3::new(
                s.roll_deg.to_radians(),
                s.inclination_deg.to_radians(),
                -s.azimuth_deg.to_radians(),
            ),
            from_quaternion: Vec3::new(
                unrotated.roll_rad,
                unrotated.pitch_rad,
                unrotated.heading_rad,
            ),
        }),
        grounded: s.is_touching_ground,
        local_up_m: None,
        wall_s: None,
        // The report's own: on the ground `state` has no acceleration, whatever this reads.
        specific_force: body_rotation.inverse() * Vec3::new(f.x, f.y, f.z),
        state,
    }
}

/// X-Plane samples converted in order, through one `LocalOrigin` as the backend does, each with
/// its `wall_s` (NaN: none).
fn xplane_samples(rows: &[(XPlaneSample, f32)]) -> Vec<Sample> {
    let mut origin = LocalOrigin::default();
    rows.iter()
        .map(|(s, wall_s)| {
            origin.update(s);
            let state = stable_flight_sitl_xplane::vehicle_state(s, origin.offset_m());
            Sample {
                t_s: s.sim_time_s,
                realflight_euler: None,
                grounded: s.on_ground,
                local_up_m: Some(s.local_position_m[1]),
                wall_s: wall_s.is_finite().then_some(*wall_s),
                specific_force: specific_force(&state),
                state,
            }
        })
        .collect()
}

/// The body specific force (FRD, m/s²) behind `state`'s acceleration: `attitude⁻¹ · (a − g)`,
/// with the acceleration up-positive and gravity NED.
fn specific_force(state: &VehicleState) -> Vec3 {
    let a = state.acceleration_mps2;
    state.attitude.inverse() * Vec3::new(a.x, a.y, -a.z - GRAVITY)
}

/// The body-frame angular velocity that turns `from` into `to` over `dt` seconds (FRD, rad/s):
/// `to = from · exp(ω·dt)`.
fn body_rate(from: &UnitQuaternion<f32>, to: &UnitQuaternion<f32>, dt: f32) -> Vec3 {
    (from.inverse() * to).scaled_axis() / dt
}

/// The rate of the ZYX Euler angles from `from` to `to` over `dt` (roll, pitch, heading), with
/// heading and roll wrapped across ±π.
fn euler_rate(from: &UnitQuaternion<f32>, to: &UnitQuaternion<f32>, dt: f32) -> Vec3 {
    let (r0, p0, h0) = euler_angles(from);
    let (r1, p1, h1) = euler_angles(to);
    Vec3::new(wrap_angle(r1 - r0), p1 - p0, wrap_angle(h1 - h0)) / dt
}

/// The specific force a still vehicle feels, in its body frame (FRD): straight up, `g`.
fn rest_specific_force(attitude: &UnitQuaternion<f32>) -> Vec3 {
    attitude.inverse() * Vec3::new(0.0, 0.0, -GRAVITY)
}

/// Running error statistics for one quantity.
#[derive(Default)]
struct Errors {
    count: usize,
    sum_squares: f32,
    max: f32,
}

impl Errors {
    fn add(&mut self, error: f32) {
        self.count += 1;
        self.sum_squares += error * error;
        self.max = self.max.max(error);
    }

    fn report(&self, unit: &str, scale: f32) -> String {
        if self.count == 0 {
            return "-".to_string();
        }
        let rms = (self.sum_squares / self.count as f32).sqrt();
        format!(
            "rms {:.3} max {:.3} {unit} (n {})",
            rms * scale,
            self.max * scale,
            self.count
        )
    }
}

/// Which |pitch| bin `pitch_rad` falls in.
fn bin(pitch_rad: f32) -> usize {
    let degrees = pitch_rad.abs().to_degrees();
    PITCH_BINS_DEG
        .windows(2)
        .position(|edges| degrees < edges[1])
        .unwrap_or(PITCH_BINS_DEG.len() - 2)
}

/// Errors per |pitch| bin for each check.
#[derive(Default)]
struct Report {
    body: [Errors; 3],
    euler: [Errors; 3],
    gravity: [Errors; 3],
    velocity: [Errors; 3],
    realflight_euler: [Errors; 3],
}

fn check(samples: &[Sample]) -> Report {
    let mut report = Report::default();
    for window in samples.windows(3) {
        let [before, now, after] = window else {
            continue;
        };
        let dt = after.t_s - before.t_s;
        if dt <= 0.0 || dt > 2.0 * MAX_GAP_S {
            continue;
        }
        let at = bin(now.state.pitch_rad);
        let reported = now.state.angular_velocity_radps;
        let body = body_rate(&before.state.attitude, &after.state.attitude, dt);
        let euler = euler_rate(&before.state.attitude, &after.state.attitude, dt);
        report.body[at].add((reported - body).norm());
        report.euler[at].add((reported - euler).norm());
        let moved = (after.state.position_m - before.state.position_m) / dt;
        report.velocity[at].add((now.state.velocity_mps - moved).norm());
    }
    for s in samples {
        let at = bin(s.state.pitch_rad);
        if s.grounded && s.state.angular_velocity_radps.norm() < STILL_RADPS {
            let expected = rest_specific_force(&s.state.attitude);
            report.gravity[at].add(expected.angle(&s.specific_force));
        }
        if let Some(euler) = &s.realflight_euler {
            let difference = (euler.reported - euler.from_quaternion).map(|d| wrap_angle(d).abs());
            report.realflight_euler[bin(euler.from_quaternion.y)].add(difference.max());
        }
    }
    report
}

fn main() {
    let args = Args::parse();
    let file = File::open(&args.capture).expect("failed to open the capture");
    let reader = BufReader::new(file);
    let samples: Vec<Sample> = match args.sim {
        Sim::Realflight => {
            let exchanges = read_capture(reader).expect("failed to read the capture");
            let body_rotation =
                UnitQuaternion::from_euler_angles(0.0, args.pitch_deg.to_radians(), 0.0);
            println!(
                "{}: {} exchanges, body rotation pitch {}°",
                args.capture.display(),
                exchanges.len(),
                args.pitch_deg
            );
            exchanges
                .iter()
                .map(|exchange| sample(exchange, &body_rotation))
                .collect()
        }
        Sim::Xplane => {
            let raw = stable_flight_sitl_xplane::capture::read_capture_with(reader, &["wall_s"])
                .expect("failed to read the capture");
            println!("{}: {} samples", args.capture.display(), raw.len());
            let rows: Vec<_> = raw
                .into_iter()
                .map(|(sample, extra)| (sample, extra[0]))
                .collect();
            xplane_samples(&rows)
        }
    };

    let report = check(&samples);
    for (at, edges) in PITCH_BINS_DEG.windows(2).enumerate() {
        println!("|pitch| {:.0}–{:.0}°:", edges[0], edges[1].min(90.0));
        println!(
            "  rate vs quaternion body rate: {}",
            report.body[at].report("rad/s", 1.0)
        );
        println!(
            "  rate vs Euler-angle rate:     {}",
            report.euler[at].report("rad/s", 1.0)
        );
        println!(
            "  gravity at rest (angle):      {}",
            report.gravity[at].report("°", 180.0 / PI)
        );
        println!(
            "  velocity vs position rate:    {}",
            report.velocity[at].report("m/s", 1.0)
        );
        if matches!(args.sim, Sim::Realflight) {
            println!(
                "  RealFlight Euler vs quat (RealFlight |pitch|): {}",
                report.realflight_euler[at].report("°", 180.0 / PI)
            );
        }
    }
    print_drift(&samples);
}

/// Prints the vertical drift section: over the whole capture, and split at its highest
/// altitude, so a flight that lands where it took off still has a climb and a descent to
/// compare.
fn print_drift(samples: &[Sample]) {
    let Some(peak) = highest(samples) else {
        return;
    };
    print_span("vertical drift, whole capture", samples);
    print_span("vertical drift, to the highest altitude", &samples[..=peak]);
    print_span(
        "vertical drift, from the highest altitude",
        &samples[peak..],
    );
}

/// The index of the sample at the highest altitude (the first, if level); `None` without
/// samples.
fn highest(samples: &[Sample]) -> Option<usize> {
    samples
        .iter()
        .enumerate()
        .reduce(|best, next| {
            if next.1.state.position_m.z > best.1.state.position_m.z {
                next
            } else {
                best
            }
        })
        .map(|(at, _)| at)
}

/// Prints one span's vertical drift, titled `title`; nothing under two samples.
fn print_span(title: &str, samples: &[Sample]) {
    let (Some(first), Some(last)) = (samples.first(), samples.last()) else {
        return;
    };
    if samples.len() < 2 {
        return;
    }
    let altitude_change_m = last.state.position_m.z - first.state.position_m.z;
    println!(
        "{title}, {:.1} to {:.1} s simulator time:",
        first.t_s, last.t_s
    );
    println!("  altitude change:              {altitude_change_m:.2} m");
    if let (Some(first_up_m), Some(last_up_m)) = (first.local_up_m, last.local_up_m) {
        println!(
            "  local_y change:               {:.2} m",
            last_up_m - first_up_m
        );
    }
    let clocks: [(&str, Option<Drift>); 2] = [
        ("simulator time", drift(samples, |s| Some(s.t_s))),
        ("wall time", drift(samples, |s| s.wall_s)),
    ];
    for (clock, drift) in clocks {
        let Some(drift) = drift else {
            continue;
        };
        println!(
            "  ∫climb dt, {clock:<14}  {:.2} m over {:.1} s: {}",
            drift.climb_integral_m,
            drift.span_s,
            percent_of(
                drift.climb_integral_m - altitude_change_m,
                altitude_change_m
            )
        );
        if let Some(w) = drift.worst_window {
            println!(
                "    worst {DRIFT_WINDOW_S:.0} s at {:.1} s: altitude rate {:.2} m/s, mean climb {:.2} m/s",
                w.start_s, w.altitude_rate_mps, w.mean_climb_mps
            );
        }
    }
    if let Some((slowest, fastest)) = clock_ratio_range(samples) {
        println!(
            "  simulator s per wall s, {DRIFT_WINDOW_S:.0} s windows: {slowest:.3} to {fastest:.3}"
        );
    }
}

/// Altitude against integrated vertical speed over a span of a capture, on one clock.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Drift {
    /// Time spanned on this clock, s.
    span_s: f32,
    /// Vertical speed (up positive) integrated over the span, by trapezoids, m.
    climb_integral_m: f32,
    /// The window of [`DRIFT_WINDOW_S`] whose altitude rate differs most from its mean
    /// vertical speed; `None` when the span is shorter.
    worst_window: Option<Window>,
}

/// One sliding window of a [`Drift`].
#[derive(Debug, Clone, Copy, PartialEq)]
struct Window {
    /// The window's start on its clock, s.
    start_s: f32,
    /// Altitude change over the window's span, m/s (up positive).
    altitude_rate_mps: f32,
    /// Mean vertical speed over the window, m/s (up positive).
    mean_climb_mps: f32,
}

/// The [`Drift`] of `samples` on the clock `time_s` reads, `None` with fewer than two samples
/// on it. Steps where the clock doesn't advance (a pause, a repeated row) add nothing.
fn drift(samples: &[Sample], time_s: impl Fn(&Sample) -> Option<f32>) -> Option<Drift> {
    let timed: Vec<(f32, &Sample)> = samples
        .iter()
        .filter_map(|s| time_s(s).map(|t| (t, s)))
        .collect();
    let (first, last) = (timed.first()?, timed.last()?);
    if timed.len() < 2 {
        return None;
    }
    // Running integral of vertical speed at each sample, m.
    let mut integral_m = Vec::with_capacity(timed.len());
    let mut total_m = 0.0;
    integral_m.push(total_m);
    for pair in timed.windows(2) {
        let [(t0, before), (t1, after)] = pair else {
            continue;
        };
        let dt_s = (t1 - t0).max(0.0);
        let mean_climb_mps = 0.5 * (before.state.velocity_mps.z + after.state.velocity_mps.z);
        total_m += mean_climb_mps * dt_s;
        integral_m.push(total_m);
    }
    Some(Drift {
        span_s: last.0 - first.0,
        climb_integral_m: total_m,
        worst_window: worst_window(&timed, &integral_m),
    })
}

/// The window (see [`windows`]) whose altitude rate and mean vertical speed differ most.
fn worst_window(timed: &[(f32, &Sample)], integral_m: &[f32]) -> Option<Window> {
    let times_s: Vec<f32> = timed.iter().map(|(t, _)| *t).collect();
    let mut worst: Option<(f32, Window)> = None;
    for (start, end) in windows(&times_s) {
        let ((t0, s0), (t1, s1)) = (timed[start], timed[end]);
        let span_s = t1 - t0;
        let window = Window {
            start_s: t0,
            altitude_rate_mps: (s1.state.position_m.z - s0.state.position_m.z) / span_s,
            mean_climb_mps: (integral_m[end] - integral_m[start]) / span_s,
        };
        let gap_mps = (window.altitude_rate_mps - window.mean_climb_mps).abs();
        if worst.is_none_or(|(most, _)| gap_mps > most) {
            worst = Some((gap_mps, window));
        }
    }
    worst.map(|(_, window)| window)
}

/// Simulator seconds per wall second over the slowest and fastest [`DRIFT_WINDOW_S`] of wall
/// time; `None` without `wall_s` or a window that long.
fn clock_ratio_range(samples: &[Sample]) -> Option<(f32, f32)> {
    let (wall_s, sim_s): (Vec<f32>, Vec<f32>) = samples
        .iter()
        .filter_map(|s| s.wall_s.map(|wall_s| (wall_s, s.t_s)))
        .unzip();
    let mut range: Option<(f32, f32)> = None;
    for (start, end) in windows(&wall_s) {
        let ratio = (sim_s[end] - sim_s[start]) / (wall_s[end] - wall_s[start]);
        range = Some(range.map_or((ratio, ratio), |(low, high)| {
            (low.min(ratio), high.max(ratio))
        }));
    }
    range
}

/// The sliding windows over `times_s` (nondecreasing), as index pairs: each starts at a
/// sample and ends at the first sample at least [`DRIFT_WINDOW_S`] after it; a start too late
/// to have one has no window.
fn windows(times_s: &[f32]) -> Vec<(usize, usize)> {
    let mut pairs = Vec::new();
    let mut end = 0;
    for (start, t0_s) in times_s.iter().enumerate() {
        end = end.max(start + 1);
        while end < times_s.len() && times_s[end] - t0_s < DRIFT_WINDOW_S {
            end += 1;
        }
        if end == times_s.len() {
            break;
        }
        pairs.push((start, end));
    }
    pairs
}

/// `error_m` and its share of `of_m`'s size; the share left out when `of_m` is under 1 m.
fn percent_of(error_m: f32, of_m: f32) -> String {
    if of_m.abs() < 1.0 {
        return format!("off by {error_m:+.2} m");
    }
    format!(
        "off by {error_m:+.2} m ({:+.1}%)",
        100.0 * error_m / of_m.abs()
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use assert2::check;

    const DT: f32 = 0.004;

    /// A vehicle turning at `body_radps` (FRD) from `start`, sampled every `DT`.
    fn turning(start: UnitQuaternion<f32>, body_radps: Vec3, n: usize) -> Vec<Sample> {
        let step = UnitQuaternion::from_scaled_axis(body_radps * DT);
        let mut attitude = start;
        (0..n)
            .map(|i| {
                let (roll_rad, pitch_rad, heading_rad) = euler_angles(&attitude);
                let state = VehicleState {
                    attitude,
                    angular_velocity_radps: body_radps,
                    roll_rad,
                    pitch_rad,
                    heading_rad,
                    ..Default::default()
                };
                attitude *= step;
                Sample {
                    t_s: i as f32 * DT,
                    realflight_euler: Some(RealFlightEuler {
                        reported: Vec3::new(roll_rad, pitch_rad, heading_rad),
                        from_quaternion: Vec3::new(roll_rad, pitch_rad, heading_rad),
                    }),
                    grounded: false,
                    local_up_m: None,
                    wall_s: None,
                    specific_force: Vec3::zeros(),
                    state,
                }
            })
            .collect()
    }

    /// Body rates are recovered from the quaternions at any attitude, including nose-up;
    /// pitched, they no longer look like Euler rates.
    #[test]
    fn recovers_body_rates_and_tells_euler_rates_apart() {
        let rate = Vec3::new(0.3, -0.2, 0.5);
        // (roll, pitch, heading) of the start, Euler error expected
        let cases = [((0.0, 0.0, 0.0), false), ((0.1, 1.2, 0.5), true)];
        for ((roll, pitch, heading), euler_differs) in cases {
            let start = UnitQuaternion::from_euler_angles(roll, pitch, heading);
            let report = check(&turning(start, rate, 50));

            let at = bin(pitch);
            check!(report.body[at].max < 1e-3, "{pitch}");
            check!((report.euler[at].max > 0.1) == euler_differs, "{pitch}");
        }
    }

    /// At rest the specific force points up: along FRD −z level, and along +x nose-up.
    #[test]
    fn rest_specific_force_follows_the_attitude() {
        let level = UnitQuaternion::identity();
        let nose_up = UnitQuaternion::from_euler_angles(0.0, std::f32::consts::FRAC_PI_2, 0.0);
        check!((rest_specific_force(&level) - Vec3::new(0.0, 0.0, -GRAVITY)).norm() < 1e-4);
        check!((rest_specific_force(&nose_up) - Vec3::new(GRAVITY, 0.0, 0.0)).norm() < 1e-4);
    }

    /// A hover-level model (the eXplora) at rest on its tail, RealFlight-level: with a 90° body
    /// rotation it reads nose up, gravity along −x, and the gravity check passes; RealFlight's
    /// Euler angles are still compared in RealFlight's frame, where it reads level.
    #[test]
    fn body_rotation_reads_a_hover_level_rest_as_nose_up() {
        use stable_flight_sitl_realflight::realflight_bridge::{Quaternion, SimulatorState};
        let exchange = CapturedExchange {
            state: SimulatorState {
                orientation: Quaternion {
                    w: 1.0,
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                acceleration_body_mps2: [0.0, 0.0, -GRAVITY].into(),
                is_touching_ground: true,
                ..Default::default()
            },
            channels: Default::default(),
        };
        let nose_up = UnitQuaternion::from_euler_angles(0.0, std::f32::consts::FRAC_PI_2, 0.0);
        let s = sample(&exchange, &nose_up);
        check!((s.state.pitch_rad.to_degrees() - 90.0).abs() < 0.05);
        check!((s.specific_force - Vec3::new(GRAVITY, 0.0, 0.0)).norm() < 1e-4);

        let report = check(&[s]);
        check!(report.gravity[2].count == 1);
        check!(report.gravity[2].max < 1e-3);
        check!(report.realflight_euler[0].count == 1);

        // A report whose force is tipped 45° from gravity shows it.
        let mut tipped = exchange;
        tipped.state.acceleration_body_mps2 = [GRAVITY, 0.0, -GRAVITY].into();
        let error_rad = check(&[sample(&tipped, &nose_up)]).gravity[2].max;
        check!((error_rad.to_degrees() - 45.0).abs() < 0.1);
    }

    /// Pitch bins split at 60° and 80°, and ±90° falls in the last.
    #[test]
    fn bins_by_absolute_pitch() {
        let degrees = |d: f32| d.to_radians();
        check!(bin(degrees(10.0)) == 0);
        check!(bin(degrees(-70.0)) == 1);
        check!(bin(degrees(90.0)) == 2);
        check!(bin(degrees(-90.0)) == 2);
    }

    /// An X-Plane capture flown north at 10 m/s on its local frame (z falling) converts to a
    /// northward velocity matching the position change, and at rest on the ground its zero
    /// kinematic acceleration reads as gravity straight up. A negated axis would fail both.
    #[test]
    fn checks_xplane_velocity_and_rest() {
        let raw: Vec<(XPlaneSample, f32)> = (0..20)
            .map(|i| {
                let t_s = i as f32 * 0.01;
                let sample = XPlaneSample {
                    sim_time_s: t_s,
                    quaternion: [1.0, 0.0, 0.0, 0.0],
                    local_position_m: [0.0, 0.0, -10.0 * t_s],
                    local_velocity_mps: [0.0, 0.0, -10.0],
                    latitude_deg: 46.3,
                    longitude_deg: 11.0,
                    origin_deg: [46.0, 11.0],
                    on_ground: true,
                    ..Default::default()
                };
                (sample, f32::NAN)
            })
            .collect();
        let samples = xplane_samples(&raw);
        check!(samples[5].wall_s.is_none());
        check!((samples[5].state.velocity_mps - Vec3::new(10.0, 0.0, 0.0)).norm() < 1e-4);

        let report = check(&samples);
        check!(report.velocity[0].count == 18);
        check!(report.velocity[0].max < 1e-2);
        check!(report.gravity[0].max < 1e-3);
        check!(report.realflight_euler[0].count == 0);
    }

    /// Stalls (gaps past `2 · MAX_GAP_S`) are left out of the rate checks.
    #[test]
    fn skips_stalls() {
        let mut samples = turning(UnitQuaternion::identity(), Vec3::new(0.0, 0.0, 1.0), 3);
        samples[2].t_s = 1.0;
        let report = check(&samples);
        check!(report.body[0].count == 0);
    }

    /// A vehicle sampled every 0.1 s of simulator time for `duration_s`, its altitude rising
    /// at `altitude_rate_mps` while it reports `climb_mps`, and its wall clock running
    /// `wall_per_sim` wall seconds per simulator second.
    fn climbing(
        duration_s: f32,
        altitude_rate_mps: f32,
        climb_mps: f32,
        wall_per_sim: f32,
    ) -> Vec<Sample> {
        let step_s = 0.1;
        let count = (duration_s / step_s).round() as usize + 1;
        (0..count)
            .map(|i| {
                let t_s = i as f32 * step_s;
                Sample {
                    t_s,
                    realflight_euler: None,
                    grounded: false,
                    local_up_m: None,
                    wall_s: Some(t_s * wall_per_sim),
                    specific_force: Vec3::zeros(),
                    state: VehicleState {
                        position_m: Vec3::new(0.0, 0.0, 100.0 + altitude_rate_mps * t_s),
                        velocity_mps: Vec3::new(0.0, 0.0, climb_mps),
                        ..Default::default()
                    },
                }
            })
            .collect()
    }

    /// Integrated vertical speed matches the altitude change when vertical speed is
    /// altitude's rate, and falls short in proportion when it reads low; the worst window
    /// shows both rates.
    #[test]
    fn integrates_vertical_speed_against_altitude() {
        // altitude rate, reported climb (m/s), expected integral over 20 s (m)
        let cases = [(-4.0, -4.0, -80.0), (-5.0, -4.0, -80.0), (2.0, 2.5, 50.0)];
        for (altitude_rate_mps, climb_mps, integral_m) in cases {
            let samples = climbing(20.0, altitude_rate_mps, climb_mps, 1.0);
            let drift = drift(&samples, |s| Some(s.t_s)).expect("a drift");

            check!((drift.span_s - 20.0).abs() < 1e-3);
            check!(
                (drift.climb_integral_m - integral_m).abs() < 1e-2,
                "{altitude_rate_mps}"
            );
            let window = drift.worst_window.expect("a window");
            check!((window.altitude_rate_mps - altitude_rate_mps).abs() < 1e-3);
            check!((window.mean_climb_mps - climb_mps).abs() < 1e-3);
        }
    }

    /// The window that disagrees most is the one reported: a steady descent agreeing with
    /// its altitude but for one 5 s stretch where vertical speed reads 1 m/s low.
    #[test]
    fn finds_the_worst_window() {
        let mut samples = climbing(30.0, -4.0, -4.0, 1.0);
        for s in &mut samples {
            if (10.0..15.0).contains(&s.t_s) {
                s.state.velocity_mps.z = -3.0;
            }
        }
        let window = drift(&samples, |s| Some(s.t_s))
            .and_then(|d| d.worst_window)
            .expect("a window");

        check!((window.start_s - 10.0).abs() < 0.15);
        check!((window.altitude_rate_mps + 4.0).abs() < 1e-3);
        check!((window.mean_climb_mps + 3.0).abs() < 0.1);
    }

    /// On a wall clock running slower than the simulator's (1.25 simulator s per wall s),
    /// integrating over wall time reads the descent short by the same factor, as #701's laps
    /// could; simulator time still agrees, and the clock ratio shows it.
    #[test]
    fn reads_a_slow_wall_clock() {
        let samples = climbing(20.0, -5.0, -5.0, 0.8);

        let sim = drift(&samples, |s| Some(s.t_s)).expect("a drift");
        let wall = drift(&samples, |s| s.wall_s).expect("a drift");

        check!((sim.climb_integral_m + 100.0).abs() < 1e-2);
        check!((wall.climb_integral_m + 80.0).abs() < 1e-2);
        let wall_window = wall.worst_window.expect("a window");
        check!((wall_window.altitude_rate_mps + 6.25).abs() < 1e-2);
        let (slowest, fastest) = clock_ratio_range(&samples).expect("a ratio");
        check!((slowest - 1.25).abs() < 1e-3);
        check!((fastest - 1.25).abs() < 1e-3);
    }

    /// A pause (simulator time frozen while rows arrive) adds nothing to the simulator-time
    /// integral, and reads as 0 simulator s per wall s.
    #[test]
    fn a_pause_adds_nothing() {
        let mut samples = climbing(10.0, 0.0, 3.0, 1.0);
        // Simulator time frozen at 2 s from the 21st row on; the wall clock keeps going.
        for s in samples.iter_mut().skip(20) {
            s.t_s = 2.0;
        }
        let sim = drift(&samples, |s| Some(s.t_s)).expect("a drift");
        check!((sim.climb_integral_m - 6.0).abs() < 1e-3);
        check!(sim.worst_window.is_none());
        let (slowest, _) = clock_ratio_range(&samples).expect("a ratio");
        check!(slowest.abs() < 1e-6);
    }

    /// Without two samples on a clock, or a window that long, there's nothing to report.
    #[test]
    fn needs_two_samples_and_a_full_window() {
        let one = climbing(0.0, 1.0, 1.0, 1.0);
        check!(drift(&one, |s| Some(s.t_s)).is_none());
        check!(drift(&climbing(3.0, 1.0, 1.0, 1.0), |_| None).is_none());

        let short = drift(&climbing(3.0, 1.0, 1.0, 1.0), |s| Some(s.t_s)).expect("a drift");
        check!(short.worst_window.is_none());
        check!(clock_ratio_range(&climbing(3.0, 1.0, 1.0, 1.0)).is_none());
    }

    /// The error reads as a share of the altitude change, except for a change under 1 m.
    #[test]
    fn states_the_error_as_a_share_of_the_change() {
        check!(percent_of(-2.0, -100.0) == "off by -2.00 m (-2.0%)");
        check!(percent_of(0.5, 0.4) == "off by +0.50 m");
    }

    /// The split falls on the highest altitude, the first of a level stretch; none without
    /// samples.
    #[test]
    fn splits_at_the_highest_altitude() {
        let mut samples = climbing(0.5, 0.0, 0.0, 1.0);
        for (s, z) in samples.iter_mut().zip([1.0, 4.0, 9.0, 9.0, 3.0, f32::NAN]) {
            s.state.position_m.z = z;
        }
        check!(highest(&samples) == Some(2));
        check!(highest(&climbing(2.0, 0.0, 0.0, 1.0)) == Some(0));
        check!(highest(&[]).is_none());
    }
}
