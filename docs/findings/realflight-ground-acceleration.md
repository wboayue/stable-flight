# RealFlight's vertical acceleration on the ground jumps past 10% of 1 g on one tick in five

**Measured:** 2026-12-06, RealFlight, QuadCopterX, Eli Field, `copter-companion-realflight
--estimator complementary`, disarmed on the ground for 36 s at 248 Hz. **Data:** #728.

On the ground `RealFlightVehicle` takes the vertical acceleration from the change in climb rate
between ticks (its Frames rustdoc), and RealFlight's climb rate there jitters by up to 0.03 m/s
from tick to tick. Recomputed from the recorded climb rate (3 decimals, so 0.25 m/s² per step),
over the first 36 s about one tick in five read more than 0.98 m/s² (10% of 1 g; 1,860–1,950
ticks of 8,950–9,140, depending on where the window starts), up to 27 m/s², and the longest
stretch without one was 0.79 s. The body rates over the same time stayed under 0.15 rad/s.

**So:** an estimator that starts its alignment over on one accelerometer reading outside a 10%
gate never aligns there; `ComplementaryFilter` leaves such readings out of its tilt instead.
