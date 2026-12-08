# X-Plane's simulator clock runs ahead of the wall clock

**Measured:** 2026-12-08, X-Plane 12, Alia 250, Oceano (L52),
`quadplane-auto-xplane flights/alia_descent_lap.csv` with `capture-state-xplane` beside it
(two UDP clients at once, no resubscribes; one run). **Data:** #701.

Over the 868 s capture, X-Plane's `sim_time_s` advanced 1.116 s per second of the host's clock,
between 1.04 and 1.20 over 5 s windows (`check_frames`: 1.039–1.199): never at or below 1.
Vertical speed integrated over simulator time matched the altitude change (`elevation`)
within 1.0% (`local_vy` alone, which misses the earth's curvature under X-Plane's flat local
frame, [xplane-local-frame-is-flat](xplane-local-frame-is-flat.md)) and within 0.1 m with the
curvature added: 401.2 m up from the spawn and back down. Integrated over the wall clock, the
same speed read 9–11% short on both: 363.5 m up, −356.0 m down.

A recorder row's `wall_s` is the host's clock, so on X-Plane an altitude rate differenced over
it reads high by the clock ratio, and vertical speed integrated over it reads short. A loop ticking
4 ms of wall clock covers about 4.5 ms of X-Plane's physics, so the X-Plane examples scale each
tick's `dt` to X-Plane's clock
([xplane-long-frames-step-ahead](xplane-long-frames-step-ahead.md), #789).

**So:** read X-Plane runs over simulator time: the recorder's `sim_time_s` (the X-Plane
examples write it; `lap_stats` times laps by it), or a capture's (`check_frames --sim xplane`
reports both clocks); else by vertical speed rather than altitude differenced over `wall_s`.
The other way round, a slow loop slows the controller's clocks against the simulator's
([low-tick-rate-slows-clocks](low-tick-rate-slows-clocks.md)).
