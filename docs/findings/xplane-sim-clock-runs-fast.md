# X-Plane's simulator clock runs ahead of the wall clock

**Measured:** 2026-12-08, X-Plane 12, Alia 250, Oceano (L52),
`quadplane-auto-xplane flights/alia_descent_lap.csv` with `capture-state-xplane` beside it
(two UDP clients at once, no resubscribes; one run). **Data:** #701.

Over the 868 s capture, X-Plane's `sim_time_s` advanced 1.116 s per second of the host's clock,
between 1.04 and 1.20 over 5 s windows (`check_frames`: 1.039–1.199): never at or below 1.
Vertical speed (`local_vy`) integrated over simulator time matched the altitude change
(`elevation`) within 1.0%: 397.2 m against 401.2 m on the climb straight up over the spawn,
and −397.2 m against −401.2 m on the way down. Integrated over the wall clock, the same speed
read 10–12% short: 359.9 m up, −352.4 m down. `local_y` changed with `local_vy`'s integral to
0.01 m; its 1% shortfall against `elevation` came on the vertical climb, with no horizontal
travel, so it isn't the earth's curvature under the flat local frame.

A recorder row's `wall_s` is the host's clock, so on X-Plane an altitude rate differenced over
it reads high by the clock ratio, and vertical speed integrated over it reads short. The flight
loop's ticks are wall-clock too: each 4 ms tick covers about 4.5 ms of X-Plane's physics
(#789).

**So:** read X-Plane runs over simulator time (a capture's `sim_time_s`;
`check_frames --sim xplane` reports both clocks), or by vertical speed rather than altitude
differenced over `wall_s` (`lap_stats`' peak sink); a sim-time column in the recorder is #790.
The other way round, a slow loop slows the controller's clocks against the simulator's
([low-tick-rate-slows-clocks](low-tick-rate-slows-clocks.md)).
