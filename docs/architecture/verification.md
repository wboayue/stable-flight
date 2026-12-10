Part of the [architecture overview](../../architecture.md).

## Verification

Flight logic is verified in three tiers. The first proves the code; the other two confirm that
what was proved holds on a richer plant and on real hardware.

| Tier | What it shows | Runs | Who |
|---|---|---|---|
| **Automated** | Every behavior of core flight logic, on unit tests and the deterministic in-repo sim | `cargo test` on every PR, in CI | CI |
| **RealFlight suite** | Scripted flights per airframe hold their pass bands on a plant the sim doesn't model | PRs that change flight behavior (the flights that cover the change), settings that depend on a sim gap, releases | maintainer at the simulator |
| **Board suite** | The board, its sensors, and its outputs work as the firmware assumes | Firmware and driver changes, before any flight on hardware | whoever has the board |

### Automated: the proof

Core flight logic (estimation, controllers, guidance, stabilizers, mixers, commanders,
failsafes, transitions) is verified by automated tests: unit tests beside the code, and
closed-loop flights on `stable-flight-sim` in its `tests/`. The sim is deterministic and
lockstep, so a test reruns to the same numbers and a failure reproduces on any machine.

- A behavior that only a simulator flight or the board has shown isn't verified: reproduce it
  on the sim and land the test with the fix or the feature.
- Bands come from cited targets or measured values with stated margins (AGENTS.md
  **Testing**), so a regression and a tuning gap both fail.
- A behavior the sim can't show yet waits on a sim change or stays `#[ignore]`d with its issue;
  it is never left to manual flights alone without the gap being written down.

### Keeping the sim trustworthy

The automated tier is only as good as the sim. The sim is held to the same standard as the
flight code, and grows when flight logic needs it:

- **Deterministic always.** Fixed `dt`, seeded noise, no wall clock or thread timing. A test
  that flakes is a bug in the sim or the test, never a rerun.
- **Physics has its own tests.** The sim's models pass the conformance scenarios and unit tests
  of their physics (forces, moments, limits at any angle of attack), so a closed-loop failure
  points at the flight code, not the plant.
- **Grow it from evidence.** When RealFlight or the board shows a behavior the sim doesn't
  reproduce and flight logic depends on it, extend the model: fit the effect to the measured
  data, record the data in [`docs/findings/`](../findings/README.md), and add the test that
  needed it. A gap not worth modeling yet goes in the sim README's **Limits** with an issue, and
  the RealFlight suite covers it until then.
- **Limits stay current.** A PR that closes a gap removes it from **Limits**; one that finds a
  gap adds it. Settings that depend on a listed gap need a RealFlight flight.
- **Ranges over one plant.** Perturbations (delay, noise, mismatch, wind) sweep plausible
  plants, so a test passes on the family a real airframe falls in, not one fitted model
  ([sim design](simulators.md#in-repo-simulator)).
- **Robust to misuse.** A model given an extreme state (NaN, a stall, inverted flight, a
  saturated actuator) stays finite and bounded, so a flight-code bug shows as a failed band,
  not a crashed test harness.

### RealFlight suite: confirmation

RealFlight's plants are richer than the sim's (prop wash, wind, ground handling) and
independent of it. The suite flies each airframe's scripts from `flights/` under `watch_run`
and judges each run against bands, as a report and an exit status
([#819](https://github.com/wboayue/stable-flight/issues/819), planned; until then the
[flight-check skill](../../.claude/skills/flight-check/SKILL.md) picks the flights). It isn't
in CI: RealFlight needs a Windows host and isn't deterministic. A suite failure is reproduced
on the sim before it's fixed; one the sim can't reproduce is a sim gap (above).

### Board suite: hardware

`just board-check` runs from the host over the link and `fc_diag`: the board alive and on time,
each sensor present, at its rate, plausible at rest, and oriented right (guided tilts and turns),
and the outputs with props off ([#820](https://github.com/wboayue/stable-flight/issues/820),
planned). Each driver adds its check when it lands. Bands cite a datasheet or the part's
[spec sheet](../hardware/README.md). The firmware only answers diagnostics; the host judges.

### Rejected

- **RealFlight or X-Plane as the proof.** Not deterministic, not in CI, and a run takes the
  maintainer's simulator: a regression would surface only when someone flies.
- **Hardware-in-the-loop as the proof.** HIL ([#243](https://github.com/wboayue/stable-flight/issues/243))
  checks the firmware's wiring and timing against RealFlight; it confirms, like the RealFlight
  suite, and rests on the same plant.
- **A fitted copy of a RealFlight model.** It would pass on one simulated plant and say nothing
  about the next airframe ([sim design](simulators.md#in-repo-simulator)).
