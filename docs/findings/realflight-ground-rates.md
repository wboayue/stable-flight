# RealFlight reports false body rates while the aircraft sits on the ground

**Measured:** 2026-12-05, RealFlight, QuadCopterX, Eli Field, `copter-companion-realflight
--estimator complementary` (#421's flight check). **Data:** #728, #79.

On the ground for the 5 s before arming, the reported pitch rate added up to about +2.8°
(2.7–2.9°, by how the rates are summed) while the reported attitude pitched −0.35°, and the
roll rate to −0.4° with the roll unchanged; by 6 s, just before liftoff, the pitch rates and
the pitch were 3.5–3.7° apart. The complementary filter,
fed a gyro synthesized from those rates, read the pitch 4.0° off by the time it armed, and
carried 3–4° of tilt error through the climb and hover. Earlier, a QuadCopterX at rest for 10 s
reported rates adding up to 8° of pitch while it pitched 0.4° (#79). In the air the reported
rates, turned into an attitude, stay within 0.75° of the reported one over any 2 s of the 25 s
flight.

**So:** on the ground `RealFlightVehicle` takes the body rates from the change in attitude
between ticks, not from the report.
