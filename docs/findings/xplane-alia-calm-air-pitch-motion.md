# X-Plane's Alia 250 moves in pitch and airspeed in calm air, unforced by its controls

**Measured:** 2026-12-08, X-Plane 12, Alia 250, Oceano (L52),
`quadplane-auto-xplane` on the transition lap with a 40 s hover over home, weather as set and
with wind, gusts, turbulence, and thermals at 0; six more laps on `main`; a
`capture-state-xplane` capture beside a descent lap. **Data:** #582.

Calm air leaves the motion unchanged (pitch peak to peak, 0.1 s smoothed):

| Leg | Weather as set | Calm |
|---|---|---|
| Copter, 10 m/s at 65 m | 1.24° | 1.29° |
| Hover over home, still | 1.31° | 1.37° |
| Plane, level at 50 m/s | 2.44° | 2.59° |
| Plane, 45 m/s | 3.65° | 3.88° |

On the plane legs, X-Plane's speed along the flight path swings about ±0.1 m/s² at periods of
0.6 s and about 1 s, in its own acceleration dataref and over simulator time. The pitch
setpoint follows it through total energy control's airspeed rate (in phase, at 0.56–0.66 s in
every lap), and the attitude loops track that setpoint within 0.16–0.30° RMS. Neither the
controls nor X-Plane's frame timing drive this acceleration:

- **Pusher:** it reacts to the acceleration, at −0.5 throttle per m/s² of the filtered airspeed
  rate. To drive ±0.1 m/s² at 0.6 s it would need about 10 m/s² per unit of throttle; it has
  about 2. Over 100 s at 50 m/s with the pusher pinned at full, the acceleration at 0.6–1 s is
  as large as with it active.
- **Pitch through gravity:** 17 times too small at 0.6 s; pitch lags airspeed by 93° there.
- **Frame timing:** averaged around X-Plane's long frames (one in twelve, about 36 ms of
  simulator time), the acceleration moves ±0.01 m/s² against a 0.12 m/s² spread, and the hover's
  pitch acceleration ±0.01 °/s² against 1.9.

The still hover has the copter leg's 3.5–4 s pitch motion too, so it isn't a moment that grows
with forward speed. On `stable-flight-sim`'s Alia with X-Plane's gains, replaying the captured
X-Plane frames as held samples (the plant stepped only at each recorded frame, by its simulator
step; commands written on the first tick after a frame, as `XPlaneVehicle` writes them) leaves
pitch peak to peak at 0.011° on the copter leg, 0.011° level, and 0.10° at 45 m/s, against
0.012°, 0.012°, and 0.029° in lockstep.

**So:** the Alia's pitch motion in X-Plane comes from X-Plane's plant, which the sim model
leaves out (`stable-flight-sim` README, **Limits**). A sim run that holds pitch steady doesn't
predict X-Plane's peak to peak; compare X-Plane runs with each other.
