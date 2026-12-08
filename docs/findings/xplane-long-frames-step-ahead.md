# X-Plane steps a long frame further than it took

**Measured:** 2026-12-08, X-Plane 12, Alia 250, Oceano (L52), `capture-state-xplane` with
X-Plane's timing datarefs: 180 s on the ground with no flight example, and beside
`quadplane-auto-xplane flights/alia_descent_lap.csv` (865 s). **Data:** #789.

X-Plane's simulator time ran 1.098 times the host's on the ground and 1.114 over the lap. Its
time step (`sim/operation/misc/frame_rate_period`) matched each frame's simulator time advance
on 95.5% of frames and summed to it within 0.4 s over the lap (963.2 s against 963.6 s). Its
smoothed frame time (`sim/time/framerate_period`) summed to the wall's instead: 864.0 s against
864.8 s. The difference sat in long frames: one frame in twelve took about 25 ms to arrive and
stepped the simulator about 36 ms, with no make-up after:

| Frame's simulator step | Frames (lap) | Simulator | Wall |
|---|---|---|---|
| under 9.5 ms | 67,151 | 508.2 s | 504.9 s |
| 9.5–30 ms | 12,479 | 191.3 s | 179.6 s |
| over 30 ms | 7,249 | 264.1 s | 180.2 s |

On the ground the long frames gave 52.0 s of simulator time for 35.9 s of wall, so they come
without the flight loop's writes. The settings that would scale the clock read nominal
throughout both captures: `sim_speed` 1, `ground_speed_flt` 1, `time_ratio` 1,
`override_timestep` 0. X-Plane's own `sim_speed_actual` averaged 1.04–1.05.

**So:** on X-Plane a loop ticking on the host's clock reads every `dt`-based term on the wrong
time base; the X-Plane examples scale `dt` by the measured ratio
([flight loop](../architecture/flight-loop.md#real-time-loop-management)). Read a run's time
from the simulator ([xplane-sim-clock-runs-fast](xplane-sim-clock-runs-fast.md)).
