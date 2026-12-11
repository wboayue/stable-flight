# RealFlight's vertical acceleration on the ground jumps past 10% of 1 g on one tick in five

**Measured:** 2026-12-06, RealFlight, QuadCopterX, Eli Field, `copter-companion-realflight
--estimator complementary`, disarmed on the ground for 36 s at 248 Hz. **Data:** #728.

On the ground `RealFlightVehicle` takes the vertical acceleration from the change in climb rate
between ticks (its Frames rustdoc), and RealFlight's climb rate there jitters by up to 0.03 m/s
from tick to tick. Recomputed from the recorded climb rate (3 decimals, so 0.25 m/s² per step),
over the first 36 s about one tick in five read more than 0.98 m/s² (10% of 1 g; 1,860–1,950
ticks of 8,950–9,140, depending on where the window starts), up to 27 m/s², and the longest
stretch without one was 0.79 s. The body rates over the same time stayed under 0.15 rad/s.

After a landing it is denser. **Measured:** 2026-12-06, RealFlight, QuadCopterX, Evergreen,
`copter-companion-realflight --estimator complementary --drop-baro-after-s 20 --record`, a
descend touching down upright at 1.0 m/s (run 7 of PR #739). **Data:** #736. From 1 s after
touchdown, the vertical acceleration read more than 0.75 m/s² on 36% of ticks, up to 5.9 m/s²
(97 m/s² at the impact), and was never under it for 1 s in the 77 s on the ground. Its mean over
any 0.06 s read no lower than −0.43 m/s², and over any 0.1–0.2 s no lower than −0.25 m/s².
Replayed offline through a 0.1–1 s filter, with the fall read on the cut's mean, the readings
read touchdown 2.2 s after landing.

**So:** an estimator that starts its alignment over on one accelerometer reading outside a 10%
gate never aligns there; `ComplementaryFilter` leaves such readings out of its tilt instead. A
touchdown detector that wants the raw acceleration still for 1 s never reads the ground;
`DescendTouchdown` low-passes it first and reads a fall on a short window's mean.
