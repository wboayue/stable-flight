//! [`ClockRatio`]: how fast X-Plane's simulator clock runs against the host's, so the flight
//! loop's `dt` can follow the physics it steers.
//!
//! X-Plane doesn't keep its simulator clock on the wall's: on a frame that takes long to draw
//! (about 25 ms against a usual 8 ms), it steps the physics about 36 ms, and doesn't take the
//! excess back after. Its clock ran 1.10–1.11 times the wall's on the ground and over a
//! descent lap, with no setting off (`docs/findings/xplane-long-frames-step-ahead.md`).

use std::collections::VecDeque;
use std::time::{Duration, Instant};

#[cfg(test)]
mod tests;

/// The trailing span of frames the ratio is measured over. Shorter follows a burst of long
/// frames sooner but reads each one louder; at 1 s, a descent lap's loop clock stayed within
/// 1.1% of X-Plane's over every 5 s, 0.1% over the lap (#789).
const WINDOW: Duration = Duration::from_secs(1);

/// Below this span of frames (after connecting, a reset, or a pause), the ratio reads 1: a few
/// frames with one long one among them would read up to 1.5.
const MIN_SPAN: Duration = Duration::from_millis(500);

/// A simulator-time step between two frames past this, or backward, is a reset, a relocation,
/// or a restart, not time passing: the window starts over.
const MAX_STEP_S: f32 = 1.0;

/// The ratio's bounds, well clear of the 1.04–1.20 measured over 5 s windows (#789): past
/// them a stray reading would more than double or halve every `dt`.
const MIN_RATIO: f32 = 0.5;
const MAX_RATIO: f32 = 2.0;

/// Frames a window holds at X-Plane's fastest frame rate with margin: allocated once.
const CAPACITY: usize = 256;

/// Simulator seconds per host second over the last second of frames.
///
/// Fed each frame's simulator time and arrival, it reads the simulator time the window
/// covers over the wall time it covers. It reads 1 (the host's clock) until the window spans
/// half a second, while X-Plane is paused (its clock stands still, and the loop keeps the
/// wall's as before), and after a jump in simulator time or a [`restart`](Self::restart)
/// until the window fills again. It
/// stays within [0.5, 2].
///
/// `sim_time_s` is X-Plane's `total_running_time_sec`, an `f32`: its steps reach 8 ms after 18
/// hours up, which moves a 1 s window's ratio by under 1%.
#[derive(Debug)]
pub(super) struct ClockRatio {
    /// (simulator time in s, arrival), oldest first.
    frames: VecDeque<(f32, Instant)>,
}

impl Default for ClockRatio {
    fn default() -> Self {
        ClockRatio {
            frames: VecDeque::with_capacity(CAPACITY),
        }
    }
}

impl ClockRatio {
    /// Adds a frame: its simulator time, whether X-Plane was paused, and when it arrived.
    /// A non-finite simulator time is ignored.
    pub(super) fn observe(&mut self, sim_time_s: f32, paused: bool, arrived: Instant) {
        if !sim_time_s.is_finite() {
            return;
        }
        if paused {
            self.frames.clear();
            return;
        }
        if let Some(&(last_s, _)) = self.frames.back() {
            let step_s = sim_time_s - last_s;
            if !(0.0..=MAX_STEP_S).contains(&step_s) {
                self.frames.clear();
            }
        }
        while self
            .frames
            .front()
            .is_some_and(|&(_, at)| arrived.saturating_duration_since(at) > WINDOW)
        {
            self.frames.pop_front();
        }
        self.frames.push_back((sim_time_s, arrived));
    }

    /// Starts the window over, as after a pause: for a stream that went silent, whose
    /// simulator clock may not have run meanwhile.
    pub(super) fn restart(&mut self) {
        self.frames.clear();
    }

    /// Simulator seconds per host second over the window, or 1 (see [`ClockRatio`]).
    pub(super) fn ratio(&self) -> f32 {
        let (Some(&(first_s, first_at)), Some(&(last_s, last_at))) =
            (self.frames.front(), self.frames.back())
        else {
            return 1.0;
        };
        let wall = last_at.saturating_duration_since(first_at);
        if wall < MIN_SPAN {
            return 1.0;
        }
        let sim_s = last_s - first_s;
        (sim_s / wall.as_secs_f32()).clamp(MIN_RATIO, MAX_RATIO)
    }
}
