use std::time::{Duration, Instant};

use approx::assert_relative_eq;
use assert2::check;

use super::*;

/// Frames every `frame_ms` of wall time from `start`, each stepping the simulator
/// `ratio` × `frame_ms`, from `sim_start_s`, for `count` frames.
fn feed(
    clock: &mut ClockRatio,
    start: Instant,
    sim_start_s: f32,
    frame_ms: u64,
    ratio: f32,
    count: u64,
) {
    for i in 0..count {
        let wall = Duration::from_millis(frame_ms * i);
        let sim_s = sim_start_s + ratio * wall.as_secs_f32();
        clock.observe(sim_s, false, start + wall);
    }
}

/// Over a full window, the ratio is the simulator's time over the wall's, within its bounds.
#[test]
fn reads_the_simulator_rate() {
    // (simulator seconds per wall second, expected)
    let rows = [
        (1.0, 1.0),
        (1.116, 1.116),
        (0.9, 0.9),
        (3.0, MAX_RATIO),
        (0.2, MIN_RATIO),
    ];
    for (rate, expected) in rows {
        let mut clock = ClockRatio::default();
        feed(&mut clock, Instant::now(), 1000.0, 10, rate, 200);
        assert_relative_eq!(clock.ratio(), expected, max_relative = 1e-3);
    }
}

/// Long frames that step the simulator past their wall time raise the ratio by their excess:
/// every tenth frame takes 25 ms and steps 36 ms, the rest 8 ms each.
#[test]
fn counts_the_excess_of_long_frames() {
    let mut clock = ClockRatio::default();
    let start = Instant::now();
    let (mut wall_ms, mut sim_s) = (0u64, 1000.0f32);
    for i in 0..300 {
        let (frame_wall_ms, frame_sim_s) = if i % 10 == 9 { (25, 0.036) } else { (8, 0.008) };
        wall_ms += frame_wall_ms;
        sim_s += frame_sim_s;
        clock.observe(sim_s, false, start + Duration::from_millis(wall_ms));
    }
    // 9 × 8 + 36 = 108 ms of simulator per 9 × 8 + 25 = 97 ms of wall.
    assert_relative_eq!(clock.ratio(), 108.0 / 97.0, max_relative = 0.02);
}

/// Only the last second counts: a rate change shows fully a second later, after a gap in the
/// frames too; a frame exactly a second old still counts.
#[test]
fn forgets_frames_older_than_the_window() {
    let mut clock = ClockRatio::default();
    let start = Instant::now();
    feed(&mut clock, start, 1000.0, 10, 1.0, 300);
    // 0.51 s without frames, the simulator 0.01 s on.
    let later = start + Duration::from_millis(3500);
    feed(&mut clock, later, 1003.0, 10, 1.2, 150);
    assert_relative_eq!(clock.ratio(), 1.2, max_relative = 1e-3);

    let mut clock = ClockRatio::default();
    clock.observe(1000.0, false, start);
    clock.observe(1000.9, false, start + WINDOW);
    assert_relative_eq!(clock.ratio(), 0.9, max_relative = 1e-3);
}

/// Until the frames span half a second (after connecting), the ratio is the host's clock.
#[test]
fn reads_one_until_the_window_spans_half_a_second() {
    // (frames 10 ms apart, expected)
    let rows = [(0, 1.0), (1, 1.0), (50, 1.0), (51, 1.2), (60, 1.2)];
    for (count, expected) in rows {
        let mut clock = ClockRatio::default();
        feed(&mut clock, Instant::now(), 1000.0, 10, 1.2, count);
        assert_relative_eq!(clock.ratio(), expected, max_relative = 1e-3);
    }
}

/// A pause, a reset (simulator time backward), and a jump forward each start the window over,
/// so the ratio reads 1 until it spans half a second again.
#[test]
fn starts_over_after_a_pause_or_a_jump() {
    // (simulator time of the frame after a second at 1.2 from 1000 s, paused)
    let rows = [(1001.2, true), (10.0, false), (1003.0, false)];
    for (sim_s, paused) in rows {
        let mut clock = ClockRatio::default();
        let start = Instant::now();
        feed(&mut clock, start, 1000.0, 10, 1.2, 101);
        check!(clock.ratio() > 1.1);
        clock.observe(sim_s, paused, start + Duration::from_millis(1010));
        check!(clock.ratio() == 1.0, "sim {sim_s} paused {paused}");
        feed(
            &mut clock,
            start + Duration::from_millis(1020),
            sim_s,
            10,
            1.2,
            60,
        );
        // The frame that started the window over sits 10 ms of wall before the rest.
        assert_relative_eq!(clock.ratio(), 1.2, max_relative = 0.03);
    }
}

/// A simulator time that isn't a number is skipped; the window keeps its frames.
#[test]
fn skips_a_non_finite_simulator_time() {
    for sim_s in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut clock = ClockRatio::default();
        let start = Instant::now();
        feed(&mut clock, start, 1000.0, 10, 1.2, 101);
        clock.observe(sim_s, false, start + Duration::from_millis(1010));
        assert_relative_eq!(clock.ratio(), 1.2, max_relative = 1e-3);
    }
}
