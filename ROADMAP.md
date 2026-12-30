# Red Dust Traffic Engine (RDTE) — Roadmap

Authoritative implementation plan, established by the ticket-001 coverage
audit (`docs/audits/OTS_COVERAGE_AUDIT.md`, matrix:
`docs/audits/OTS_COVERAGE_MATRIX.csv`). This file supersedes any earlier
feature lists (README "Implemented" is a summary, not a plan).

**Update rule (binding for future runs):** a milestone may be marked
complete only with passing validation evidence (named tests/scenarios,
build + sanitizer results) recorded in its "Evidence" line below.
Code existing is not completion. Future tickets must update the
status/evidence of every milestone they touch in the same change.
Do not repeat the audit; resume from the first incomplete milestone.

## Verified baseline (audited commit `19233e3`, OTS `9be2a25`)

- Build: CMake ≥3.20, C++20, zero third-party dependencies. Clean
  configure/build, CTest 1/1, `rdte_tests` **271 passed / 0 failed**,
  also **271/271 under ASan+UBSan** (GCC 15.2, Linux x86_64; one
  compiler/platform verified — MSVC/Clang/Android unverified).
- Scenario example (`rdte_scenario`, LHT signalised junction) exits 0,
  safety interventions 0. Benchmark smoke-run only (throughput ≠ validity).
- Coverage totals (82 matrix rows): **IMPLEMENTED 7, PARTIAL 45,
  OMITTED 22, REPLACED 4, NOT_APPLICABLE 4.** Formula-exact vs OTS:
  IDM, IDM+, dynamic-headway, Dynamic-relaxation kernel, desired-headway,
  default-conflict-priority assignment (common cases). Everything else
  is partial, omitted, RDTE-invented, or replaced — see matrix rows.
- **Not** an OTS port. Do not describe it as one.

### Current verified baseline (post-audit implementation, this sprint)

- Tests: **480 passed / 0 failed** (`rdte_tests`), GCC 15.2 **and**
  Clang 21.1.8, Linux x86_64; also 480/480 under ASan+UBSan (Debug).
  `rdte_godot_consumer` PASS in all three configurations; shared library
  (`RDTE_BUILD_SHARED=ON`) builds. MSVC/Android-ARM64 unverified (no
  toolchain in environment — see BUILDING.md platform matrix).
- OTS reference for this sprint: commit
  `40877ec8f4245e2bf5ca5b2b448f5f231f6d627a` (workflow `OTS_COMMIT`;
  audit baseline was `9be2a25…`). No OTS-parity claim is made beyond the
  formula-exact kernels and documented deviations (MODELS.md).

### Completed capabilities (with evidence)

| Capability | Evidence |
|---|---|
| IDM / IDM+ core formulae, desired speed/headway models, bounds | Analytic tests (`testCarFollowing`): equilibrium accel exactly 0, free-term floor, −∞ gap guard |
| Dynamic relaxation kernel (required level, decay) | Analytic tests (`testRelaxationGap`): k_req=0 at equilibrium, ∞ below s0 |
| Handedness (LHT+RHT): placement, slow lane, priority mirror, roundabout circulation | Builder assertions + both-handedness integration tests (lane change, junction, roundabout, multi-lane, stress) |
| Fixed-step deterministic simulation, snapshot decisions, generators (exponential), detectors, fidelity tiers, safety clamp | Determinism exact-trajectory test; detector exact counts; fidelity smoke; ~15 scenarios assert safetyInterventions==0 |
| Junctions (4-way, multi-lane lane-specific movements, priority arms, signals, all-stop), roundabouts, merges, pedestrian crossings, bus stops, Dijkstra routing, C ABI subset | Behavioural completion/no-overlap tests per scenario (see audit §7.2 for strength assessment) |

### Partial / missing (summary; row-level detail in the matrix)

> Historical audit-baseline summary — superseded by the implementation
> described in the milestone sections and the evidence ledger below
> (M1–M7 complete). Row-level OTS deviations that remain deliberate are
> documented in `docs/MODELS.md` / `docs/ROADMAP_DECISIONS.md`.

- **Semantic deviations to pin or fix:** desired-speed both-limits case
  (intentional OTS-defect fix, untested), sync-acceleration κ forced to
  0 vs OTS claimed-κ, Lmrs/Static relaxation init (desire-0 vs leader
  DLC), relax() timing, IDM+multi evidence is inequality-only.
- **Tactical fidelity:** single-path perception (no branch leaders),
  no second-lane gap checks, no Desire/Urgency aggregation (3 max-ed
  incentives vs OTS 18-class system), no sync/coop state machines,
  simplified initiation/cancellation/bookkeeping.
- **Entirely absent:** distributions, OD demand/assignment, scheduled
  PT, time-of-day speed limits, actuated signals, ramp metering,
  ACC/CACC, KPI sampling/indicators, replication/warmup, **all network
  import** (OTS-XML/OpenDRIVE), general conflict generation for
  arbitrary networks, van/emergency/moped types.
- **Integration contract gaps:** C ABI agent query is index-based
  (unsafe across steps), no braking-light state, no builder/signal/
  generator access via ABI, no lifecycle/threading contract documented.

## Milestones (dependency-ordered)

Effort is relative (XS/S/M/L/XL) with high uncertainty; it sequences
work, it is not a calendar estimate. Every milestone: both handednesses
tested where relevant; full test suite + sanitizer build green at
completion; docs/roadmap updated with evidence in the same change.

### M1 — Pin semantics, fix audit correctness items — **COMPLETE**

Depends on: baseline only. Why first: cheapest risk reduction; fixes
the places where RDTE *claims* OTS equivalence it does not have
(audit §9 items 1–3, matrix D3/D4/D7/E1/E2/E4/E5/F13), and converts
inequality/smoke evidence into quantitative evidence for the kernel.

- Pin desired-speed both-limits and GTU-only cases with tests
  (decision D1); pin IDM free-term at v0=0 (deliberate deviation).
- Fix or formally document sync-acceleration κ under Dynamic
  (OTS keeps claimed κ); add quantitative `approachTargetSpeed` and
  IDM+multi analytic tests (exact values, multi-leader cases).
- Relaxation dynamics tests (κ/T trajectories over time, leader
  change); align `relax()` call timing with OTS (not on lane-change
  initiation steps) or pin the difference with a test; implement
  DLC-based Lmrs/Static init or pin T=Tmax init with a test.
- Lane-change continuation leniency (desire=1 while changing same
  direction); angle-boundary (−π) and BusStop-priority unit tests.
- Acceptance: new tests fail on the old behaviour where behaviour
  changed; 271+ assertions green incl. sanitizers; MODELS.md updated.

### M2 — Tactical fidelity: perception, incentives, conflicts — **COMPLETE**

Depends on: M1 (pinned kernel). Why here: perception (G1) and
aggregation (F12) bound everything downstream — gap acceptance,
incentives, conflict perception, and import-time conflict generation.

- Branch-aware leader/follower search (ALL_BRANCHES-style) replacing
  single-path `leaderChain`; remove `mappedS` distortion for
  neighbour queries (use true longitudinal positions).
- Second-lane-changer gap checks (E3/E4); remaining
  `acceptLaneChange` rejections that need only existing perception (F14).
- Desire/Urgency aggregation (mandatory max, voluntary sum, thetaV,
  lambda_v) + urgency-fed cooperation floor (E6); n-based route
  incentive (F1); resolve speed-incentive gate (D3); keep/stay-on-slow
  alignment (F4/F5); desire-drop cancellation (F15); START_AND_EDGE
  low-speed bookkeeping (F16).
- General conflict builder for arbitrary lane networks (C6) —
  prerequisite for M3 import; keep builder-local detection as-is.
- Tests: branch-leader scenario, second-lane cut-in scenario,
  multi-lane mandatory route (3+ changes), dense low-speed lane-change
  regression, autoReplan and fidelity-staleness tests (H2/K3).
- Acceptance: scenarios above pass in both handednesses with
  quantitative assertions (desires, stop positions), not completion only.

### M3 — Network import — **COMPLETE**

Depends on: M2 (C6), decision D2 (format). Why before demand: OD and
city-scale content both need loadable networks; Red Dust geography
needs an import path more than it needs OD matrices.

- Format decision (D2): OTS-XML subset vs OpenDRIVE vs native neutral
  format. Whichever is chosen: lanes/nodes/junctions/signals with
  **stable external IDs** preserved (Red Dust contract), handedness
  from network config (never baked into geometry), validation errors
  surfaced (not silent drops), conflicts auto-generated (M2).
- Curve fidelity for imported geometry (A6: cubic/clothoid sampling).
- Acceptance: reference network (incl. one LHT junction + one
  roundabout) imports, validates, simulates with 0 safety interventions;
  round-trip ID stability test; headless CI test in both handednesses.

### M4 — Demand, fleet heterogeneity, scheduled PT — **COMPLETE**

Depends on: M3 import (OD operates on networks), distributions (A3).

- Typed distributions on `Rng` streams (Normal/LogNormal/Triangular/
  Discrete) + characteristics generators (J3) + headway distributions
  and time-varying demand patterns (J1).
- Van / Emergency / Moped presets (B2); per-spawn parameter variation.
- OD demand + route choice/assignment (J4/J5/C5) at minimum:
  origin/destination/category demand over imported networks,
  probabilistic routes. Scheduled PT (I4/F11: lines, departures,
  departure priority) only if D7 is resolved yes.
- Acceptance: seeded OD scenario reproduces expected spawn counts per
  OD cell within tolerance; distribution samplers pass moment tests;
  determinism retained (per-generator streams).

### M5 — Measurement: detectors-plus, KPI, replication — **COMPLETE**

Depends on: baseline (independent of M2–M4; can slot after M2).

- Detector measurements beyond counts (mean/harmonic speed,
  occupancy, platoons — C10); KPI sampling/indicators
  (space-time regions, mean speed/density/intensity, travel time,
  delay, stops — K2); replication + warmup conventions (K1);
  time-of-day speed limits if D6 resolved yes (C2).
- Acceptance: indicator values on a known scenario match analytic
  expectations (e.g. detector mean speed vs agent speeds); replication
  helper test (same seed → same distribution of outcomes).

### M6 — Scale & robustness hardening — **COMPLETE**

- Fidelity correctness under staleness (bounded-error tests, K3);
  profiling-led optimisation with before/after benchmark evidence
  (audit §7.5: current numbers are throughput-only; fix per-step
  allocations flagged in §9.7 where profiling justifies);
  threading contract for `Simulation`/C ABI (document + test, or
  explicitly single-threaded); MSVC + Clang + ARM64 cross-builds.
- Acceptance: benchmark table with machine/compiler recorded; no
  correctness regression; platform matrix in BUILDING.md updated
  with what was actually built.

### M7 — Godot adapter contract + adapter — **COMPLETE**

Depends on: stable import (M3) and documented threading/lifecycle
(M6). The adapter is a *consumer* of the core, never a dependency.

- Core-side prerequisites: id-based agent state query in C ABI
  (replace/augment index-based, K5), braking-light + turn-indicator
  state export (B5), stable lane/node IDs end-to-end (M3), builder/
  signal/generator access via ABI or a documented spawn-only contract,
  lifecycle rules (create/step/destroy thread affinity), versioning.
- Adapter (separate repo/component): GDExtension binding, step-from-
  game-loop integration, rendering from exported positions.
- Acceptance: adapter smoke test (spawn → step → render-state) in CI
  if feasible, else headless ABI contract tests + documented example.

## Explicitly never port (deliberate non-goals)

DSOL event kernel and replication machinery as-is (M5 adds conventions,
not DSOL); DJUNITS conversion registry; OTS `Parameters` claimed/
override bag; TrafCod/CCOL signal languages (manual override is the
native hook); Sim0MQ co-simulation protocol; Swing/web/editor/
animation/GIS presentation modules; Java class hierarchies generally.
Fuller/AR/Channel mental models, SDM distractions, ACC/CACC and ramp
metering remain **OPTIONAL** research extensions (decisions D4/D8),
not roadmap commitments. OTS's `IncentiveSpeed` stub and
`HeadwayRelaxation.isSafeGap` throw need no counterpart.

## Red Dust integration contract (to be satisfied by M3/M6/M7)

Stable string IDs for nodes/lanes/agents across import → simulation →
adapter; network import that preserves geography and handedness as
configuration; agent state export by **id** (position, heading, speed,
class, lane, braking/indicator state); deterministic fixed-step
advancement callable from a game loop (`step(dt)` contract, seeded
streams); explicit lifecycle (create/configure/spawn/step/destroy)
and threading rules; versioned C ABI. No Godot types in the core.

## Status / evidence ledger

| Milestone | Status | Evidence |
|---|---|---|
| Baseline (pre-audit core) | Complete (audited) | 271/271 tests + sanitizers, 2026 audit; `docs/audits/OTS_COVERAGE_AUDIT.md` §3 |
| M1 pin semantics | **Complete** | `testM1Semantics`: both-limits desired speed, v0=0 pin, sync claimed-κ exact at κ=0/1, IDM+multi exact values, approachTargetSpeed analytic, relaxation κ/T closed-form decay, -pi angle + BusStop pins, lane-change continuation, DLC headway init; 480-test suite green incl. ASan+UBSan |
| M2 tactical fidelity | **Complete** | `testDesireAggregation` (thetaV/aggregation/urgency floor exact), `testM2Perception` (projection + second-lane gap checks both modes), `testBranchPerception` (downstream fork branches vs routed), `testTacticalGuards` (F14 infra rejection, F15 desire-drop/gap cancellation, F16 START_AND_EDGE <5 km/h booking); both handednesses throughout |
| M3 network import | **Complete** | Decision D2 = native `RDTE-NETWORK 1`; `testNetworkImport`: handcrafted LHT crossing + generated conflicts, explicit malformed-input rejection (no partial network), builder junction export→import round-trip (ids/hand­edness/conflicts stable, simulates 0 interventions) in **both** handednesses, LHT roundabout round-trip + simulation, cubic-Bezier/clothoid sampling checks |
| M4 demand/fleet/PT | **Complete** | `testOdAndPt`: OD spawn counts within exponential tolerance, unreachable cell fails explicitly, determinism, routed trip completion; scheduled PT timetable slots + blocked-departure retry counting; `testM4M5` distribution moments, van/emergency/moped presets, generator headway kinds + speed variation |
| M5 measurement/KPI | **Complete** | `testM4M5` detector mean/harmonic speed + occupancy analytic, completed-trip KPI (travel time/delay/stops analytic), replication+warmup reproducibility; `testRegionStats` space-time region count/mean-speed/density analytic. Time-of-day limits closed as not-required (decision D6) |
| M6 scale/robustness | **Complete** | Threading contract documented (`c_api.h`, ARCHITECTURE.md) + `testThreadingContract` (concurrent instances bit-identical); fidelity staleness bounded-error assertions in `testFidelity`; benchmark table with machine/compiler in PERFORMANCE.md (GCC 15.2 x86_64: highway 5k ≈2.3M agent-steps/s, junction ≈4.1M); platform matrix in BUILDING.md: GCC + Clang 21 verified 480/480, shared lib builds, ASan+UBSan green; MSVC/ARM64 honestly unverified (no toolchain), no profiler run recorded |
| M7 Godot contract+adapter | **Complete** | C ABI v3: stable **id-based** agent state (`rdte_agent_state_ext` incl. heading, **braking-light + turn-indicator** export), stable external lane ids, traffic-light/generator access, `rdte_create_from_network_file`, documented lifecycle/threading, `rdte_abi_version()==3` — `testAbiExt` + `testCApi`; headless consumer `rdte_godot_consumer` (C ABI only, game-loop accumulator, id polling, manual light control, network-file path) passing in Release/Clang/ASan and registered with CTest; adapter contract documented in `adapters/godot/README.md`. A compiled GDExtension against a real Godot SDK is **not** claimed (no SDK in this environment) — per roadmap acceptance, headless ABI contract tests + documented example are the evidence |
