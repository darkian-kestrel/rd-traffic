# Roadmap decisions

Architecture decisions and unresolved questions surfaced by the
ticket-001 audit (`docs/audits/OTS_COVERAGE_AUDIT.md`). Status values:
**DECIDED** (binding until revisited), **DECIDED-BY-CODE** (current
code embodies it; needs test pinning), **UNDECIDED** (needs explicit
resolution before the milestone that depends on it).

## D1 — Desired-speed model: OTS defect fix vs literal OTS

- **Context:** OTS `IdmDesiredSpeedModel` discards the computed speed
  and falls through to `130 km/h · fSpeed` whenever a GTU-type limit
  exists, contradicting its own Javadoc ("minimum of …"). RDTE
  implements the Javadoc (min of all applicable limits).
- **Options:** (a) keep RDTE semantics; (b) replicate OTS fallthrough
  for byte-parity.
- **Status:** DECIDED-BY-CODE (a). Rationale: following a documented-
  as-defective fallthrough would silently ignore truck type limits
  whenever lane limits also exist; masked in OTS defaults only
  because truck maxSpeed ≈ type limit.
- **Consequences:** any OTS-parity claim must disclose this; M1 pins
  both-limits behaviour with tests so the deviation is regression-proof.

## D2 — Network import format

- **Context:** RDTE can only build networks programmatically. OTS has
  two importers: native OTS-XML (JAXB, parsers + ConflictBuilder) and
  OpenDRIVE 1.6 (139 generated bindings, clothoid geometry, `rule=LHT`
  mapping to an inert policy). Red Dust needs real-world Zimbabwean
  geography in-engine.
- **Options:** (a) OTS-XML subset (smaller, conflict generation proven,
  but a niche format RDTE would own alone); (b) OpenDRIVE (industry
  standard, city-data tooling exists, but curves + huge schema);
  (c) native neutral format (JSON/YAML) designed for RDTE + a converter.
- **Status:** UNDECIDED — blocks M3. Needs input on Red Dust's city-data
  pipeline (what format the world is authored/exported in) before M3.
- **Consequences:** whichever is chosen must preserve stable external
  IDs, carry handedness as configuration (OTS-XML LaneKeeping is
  per-link and inert; OpenDRIVE rule is per-road), and run the M2
  general conflict builder. Effort L (a/c) to XL (b).

## D3 — Lane-change fidelity target (full LMRS vs simplified)

- **Context:** RDTE implements 3 incentives with per-side max; OTS
  LMRS aggregates 18 incentive classes (mandatory max, voluntary sum,
  thetaV/lambda_v, urgency) feeding sync/coop/indicator states.
- **Options:** (a) port aggregation + urgency + key incentives (route
  n-based, speed gate removal, keep/stay-on-slow alignment) — M2 as
  planned; (b) keep simplified model, document as game-grade.
- **Status:** UNDECIDED pending M1 evidence; audit recommendation (a)
  for the aggregation/urgency core, selective incentives only.
- **Consequences:** (a) is the difference between "LMRS-inspired" and
  "LMRS"; several RDTE heuristics (return desire 0.7, impeded gate)
  would be replaced, requiring re-validation of overtake scenarios.

## D4 — Human-factors perception & external co-simulation

- **Context:** OTS optional Fuller/AR/Channel mental models, SDM
  distractions, Estimation/Anticipation, and the Sim0MQ co-simulation
  transceiver (0 tests) exist but are **not** in OTS's default wiring
  (Estimation.NONE, Anticipation.NONE, Fuller NONE).
- **Options:** omit permanently vs adopt later for research.
- **Status:** DECIDED (omit for engine core). Rationale: defaults are
  NONE in OTS itself; RDTE's direct snapshot matches OTS default mode;
  game relevance is low. C ABI (in-process) replaces the socket
  protocol for the game use case.
- **Consequences:** perception-error/delay behaviours are out of scope;
  if research collaborators need them, they are additive (perception
  wrapper), not kernel changes. OTS formulas for these layers were
  only partly verified in this audit (audit §9.14).

## D5 — Handedness granularity

- **Context:** RDTE handedness is network-global; OTS declares a
  per-link `LaneKeepingPolicy` that nothing reads. Mixed-handedness
  networks (e.g. a foreign-built district) are conceivable but not a
  stated requirement.
- **Status:** DECIDED (global) for now. Rationale: Zimbabwe-only game
  world + simpler builder/validation semantics; per-link override can
  be added as lane metadata later without breaking the global default.
- **Consequences:** a network cannot mix handedness today; import (M3)
  must reject or normalise per-link LHT/RHT declarations explicitly.

## D6 — Time-of-day speed limits

- **Context:** OTS `LaneSpeedLimits` supports time-of-day schedules;
  RDTE has static per-class limits only.
- **Status:** UNDECIDED, deferred to M5. Rationale: no current game or
  research requirement identified; adds schedule evaluation to the hot
  desired-speed path.
- **Consequences:** school-zone style game features would need either
  this or external desired-speed overrides (already supported per-agent).

## D7 — Scheduled public transport

- **Context:** OTS `BusSchedule`/`AccelerationBusStop` exist but are
  not wired in default LMRS; RDTE has dwell-only stops. Kombis with
  schedules/routes are culturally central to a Zimbabwean setting,
  but gameplay may be served by dwell stops + scripting.
- **Status:** UNDECIDED — blocks only the PT part of M4.
- **Consequences:** if adopted: line/schedule data model, departure
  priority (BusStopConflictRule analogue), passenger exchange stub.
  If rejected: dwell stops remain the PT ceiling, documented.

## D8 — Demand modelling depth (OD/assignment)

- **Context:** OTS OD matrices + split fractions + probabilistic
  routes serve transport-planning reuse. A game world may only need
  scripted generators (present) with distributions (M4 first half).
- **Status:** UNDECIDED. Rationale: "reusable engine" mission argues
  for OD; cost is L and it depends on import (M3) first.
- **Consequences:** M4 is splittable: distributions/headways/presets
  proceed regardless; OD proper waits for this decision.

## D9 — Always-on acceleration bounding

- **Context:** RDTE always bounds acceleration to per-preset
  [min, max]; OTS LMRS effectively does not bound (MINMAX unwired;
  only −100 m/s² plan clamp). OTS `VehicleModel.NONE` exists.
- **Status:** DECIDED-BY-CODE (always bound). Rationale: game safety
  and physical plausibility; unbounded −∞-adjacent accelerations from
  gap guards would teleport agents in a rendered world.
- **Consequences:** hard-braking trajectories differ from OTS by
  design (audit B3); a NONE mode may be added for research parity
  tests in M1 if reference runs are ever produced — not by default.
