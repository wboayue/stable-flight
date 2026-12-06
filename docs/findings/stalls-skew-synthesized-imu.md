# A host stall skews an estimator flown on synthesized sensors

**Measured:** 2026-12-05, RealFlight, QuadCopterX, Eli Field, `flights/figure_eight.csv` with
fusion-nav recorded beside the truth. **Data:** #729, #725.

The runner hands every tick the nominal 4 ms `dt`, whatever the wall-clock time between ticks
([finding](low-tick-rate-slows-clocks.md)). The synthesized gyro reads the true rate at each
tick, so through a stall the estimator integrates 4 ms of rotation per tick while RealFlight
moved through more. At 152–157 ticks/s for a second, in a 30°/s turn, fusion-nav missed 9–15°
of heading per second (27.8° worst). The stall also left its gyro bias wrong: the yaw-rate
error went from +0.27°/s before it to −0.43°/s after, and the heading drifted 12–14° off by the
end of the run.

The same code and config flew the route twice. With 416 ticks skipped in short stalls, tilt
error was 3.80° RMS (8.56° worst) and heading 5.30° RMS (17.71° worst). On a clean tick rate
they were 2.86° (4.91°) and 3.67° (5.75°).

**So:** an estimator's figures from a run with stalls aren't comparable, even when the flight
is ([flight-check](../../.claude/skills/flight-check/comparable-runs.md#tick-rate)).
