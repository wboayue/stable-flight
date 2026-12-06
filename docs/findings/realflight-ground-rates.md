# RealFlight reports false body rates while the aircraft sits on the ground

**Measured:** 2026-12-05, RealFlight, QuadCopterX, Eli Field, `copter-companion-realflight
--estimator complementary` at rest before arming (#421's flight check). **Data:** #728, #79.

At rest for the 6 s before arming, the reported pitch rate added up to +3.4° while the reported
attitude pitched −0.33°; the roll rate added up to −0.9° with the roll unchanged. The
complementary filter, fed a gyro synthesized from those rates, read the pitch 4.0° off by the
time it armed, and carried 3–4° of tilt error through the climb and hover. Earlier, a QuadCopterX
at rest for 10 s reported rates adding up to 8° of pitch while it pitched 0.4° (#79). In the air
the reported rates agree with the attitude: within 0.3° over any 2 s of the 25 s flight.

**So:** on the ground `RealFlightVehicle` takes the body rates from the change in attitude
between ticks, not from the report.
