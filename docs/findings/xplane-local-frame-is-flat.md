# X-Plane's local frame is flat: its height parts from elevation by d²/2R

**Measured:** 2026-12-08, X-Plane 12, Alia 250, Oceano (L52),
`quadplane-auto-xplane flights/alia_descent_lap.csv` with `capture-state-xplane` beside it
(one run). **Data:** #701.

X-Plane's local (OpenGL) frame is cartesian, its y axis straight up only at local (0, 0)
(X-Plane SDK, `XPLMGraphics`, coordinate systems). That point is not `lat_ref`/`lon_ref`: at
Oceano `lat_ref`/`lon_ref` read (34, −123) while the spawn sat 34.2 km east and 44.0 km south
of local (0, 0). Over the lap, `local_y` − `elevation` (from the start) followed
−Δ(local_x² + local_z²)/2R within 0.38 m through a swing from −15 to +30 m, and `local_vy`
integrated over simulator time matched `local_y` to 0.01 m. So `local_vy` is the rate of the
flat frame's height and misses the curvature's rate, (r · v)/R: 0.44 m/s at 50 m/s flying
straight away from local (0, 0) there.
Over the descent from the lap's highest point, `local_vy` integrated over simulator time ended
4.0 m (1.0%) off the elevation change; with the curvature's rate added, 0.01 m.

**So:** `vehicle_state` takes altitude from `elevation` and adds (r · v)/R to `local_vy` for
vertical speed (sitl-xplane `state.rs`); `check_frames --sim xplane` shows both against the
elevation change.
