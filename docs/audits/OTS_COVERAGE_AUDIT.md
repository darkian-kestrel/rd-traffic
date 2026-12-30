# OTS Coverage Audit — Red Dust Traffic Engine (RDTE) vs OpenTrafficSim

> **Status: COMPLETE** (ticket 001). Companion files:
> `docs/audits/OTS_COVERAGE_MATRIX.csv`, `ROADMAP.md`,
> `docs/ROADMAP_DECISIONS.md`. OTS-side details that remain unverified
> are listed in §9 item 14 — they do not block any RDTE-side status.

| Field | Value |
|---|---|
| Audit ticket | `tickets/001-ots-coverage-audit-and-roadmap.md` |
| RDTE commit audited | `19233e3d22932810ca9f964ba434f9eefb4e214b` ("docs: align audit ticket with workflow publication", single-commit history) |
| OTS commit audited | `9be2a259d3fe27447bb5a5976463d25b55b04166` (identical to the commit used by the initial implementation run; **no delta**) |
| OTS provenance | Workflow clone outside this repository at `$OTS_DIR` (`$RUNNER_TEMP/opentrafficsim`), depth-1 clone probed read-only during this audit. No OTS source was copied into this repository. |
| OTS version | 1.8.1 (root `pom.xml` `<version>1.8.1</version>`, Java 17) |
| Audit nature | Documentation/evidence only. No runtime source, public API, dependency or build behaviour was changed by this ticket. |

## 1. Scope and method

This audit was produced under ticket 001, which mandates:

- a source-backed inventory of the **full** OTS checkout (all modules),
- an inspection of **all** RDTE headers, sources, tests, examples, benchmarks
  and docs (not just README claims),
- a granular RDTE ↔ OTS coverage matrix (Markdown + CSV),
- source-level semantic comparison of every major model RDTE claims,
- a test-evidence audit, a dependency/replacement map, and a
  dependency-ordered roadmap (`ROADMAP.md`, `docs/ROADMAP_DECISIONS.md`).

Method note: build/test evidence was captured **before** writing conclusions
(§3). OTS model comparisons below cite OTS file paths and RDTE file paths so
any reader can re-trace them. Where OTS itself contains quirks, they are
recorded as observed behaviour, not assumed correct.

### 1.1 Relevance classification used in this audit

- **CORE** — required for a general-purpose microscopic traffic engine.
- **GAME-RELEVANT** — required for a real-time open-world game, may be
  sequenced after the first reusable-engine releases.
- **OPTIONAL** — research/transport-planning extensions.
- **OUT-OF-SCOPE** — presentation/editor/application functionality that must
  not live in the engine core.
- **REPLACED** — OTS infrastructure deliberately substituted by a native
  design in RDTE.
- **UNDECIDED** — needs an explicit architecture decision (recorded in
  `docs/ROADMAP_DECISIONS.md`).

### 1.2 Coverage statuses

`IMPLEMENTED` / `PARTIAL` / `OMITTED` / `REPLACED` / `NOT_APPLICABLE` /
`UNVERIFIED`, as defined by the ticket (§C). "Implemented" requires both a
working RDTE implementation **and** test evidence; a passing test alone does
not prove OTS-equivalence (see §7).

## 2. RDTE baseline inventory (audited state)

Single-commit repository at the audited commit (31 files). All line counts
below are from the audited tree.

| Area | Files | Lines |
|---|---|---|
| Public headers `include/rdte/` | `units.hpp` 104, `geometry.hpp` 109, `rng.hpp` 38, `network.hpp` 239, `driver_params.hpp` 190, `car_following.hpp` 255, `traffic_control.hpp` 66, `routing.hpp` 57, `builders.hpp` 134, `simulation.hpp` 235, `c_api.h` 49 | 1 476 |
| Implementation `src/` | `network.cpp` 54, `simulation.cpp` 1 144, `builders.cpp` 338, `builders_roundabout.cpp` 238, `c_api.cpp` 97 | 1 871 |
| Tests | `tests/test_main.cpp` | 1 180 |
| Example / benchmark | `examples/scenario.cpp` 65, `benchmarks/bench.cpp` 68 | 133 |
| Docs | `ARCHITECTURE.md` 111, `MODELS.md` 139, `NETWORK.md` 111, `REFERENCE.md` 50, `BUILDING.md` 36, `PERFORMANCE.md` 39 | 486 |
| Build | `CMakeLists.txt` (CMake ≥3.20, C++20, zero third-party deps), `.github/workflows/opencode.yml` | — |

### 2.1 What RDTE actually contains, subsystem by subsystem

- **Units/geometry/RNG** (`units.hpp`, `geometry.hpp`, `rng.hpp`):
  SI value wrappers `Length/Speed/Acceleration/Duration/Angle` (explicit
  ctor, `.si()`, arithmetic, comparisons; no cross-unit arithmetic, no
  unit-conversion registry); `Vec2` + arc-length `Polyline` (binary-search
  `pointAt`); `segmentIntersection`; splitmix64 `Rng` with
  `(seed, streamId)` seeding, `nextDouble/uniform/exponential/nextInt`.
- **Parameters/vehicle classes** (`driver_params.hpp`): per-agent
  `DriverParams` value object with OTS default values and a `validate()`;
  `GtuClass` enum (Car, Bus, Truck, Motorcycle, Bicycle, Pedestrian);
  `VehicleCharacteristics` + presets (car, kombi-as-Bus, bus, truck,
  motorcycle, bicycle, pedestrian).
- **Car following** (`car_following.hpp`, header-only pure functions):
  `desiredSpeedFromLimits`, `desiredHeadway`, `dynamicHeadwayTerm`,
  `dynamicDesiredHeadway`, `requiredRelaxationLevel`, `isSafeGap`,
  `interpolatedHeadway`, `idmFreeTerm`, `followingAccelerationEx`
  (IDM / IDM+ / IDM+multi), `synchronizationAcceleration`,
  `stopAcceleration`, `approachTargetSpeed`, `constantAccelerationStop`,
  `boundAcceleration`, `brakingLightsOn` (the last is **unused** by the
  simulation — see §6.9).
- **Network** (`network.hpp/.cpp`): `Node`, directed `Lane` (centreline
  polyline, width, lateral offset, kind, link priority, allowed-class mask,
  general + per-class speed limits, successors/predecessors, physical
  neighbours, per-side lane-change legality), `Conflict`
  (laneA/sA/laneB/sB/type/priorities), `Network::validate()`,
  `Handedness` + `slowSide/overtakingSide`, `defaultConflictPriorities`.
- **Routing** (`routing.hpp`): header-only Dijkstra over lanes
  (successor cost = lane length; legal lane-change cost = penalty 25 m).
- **Builders** (`builders.*`): two-way roads, road chains, four-way
  junction (per-movement connectors, auto-detected crossing/merge/split
  conflicts, optional two-phase lights, multi-lane arms with lane-specific
  turn permissions, per-arm priorities), roundabout (entry merges yield),
  pedestrian crossings. Handedness drives lane placement, priority-to-the-
  side and roundabout circulation.
- **Traffic control** (`traffic_control.hpp`): `SignalProgram` as a pure
  function of time + offset (phases, cycle), `TrafficLight` with manual
  override and `allowTurnOnRed`; `twoPhaseProgram` helper. No actuated/
  adaptive control.
- **Simulation** (`simulation.hpp/.cpp`, the core, 1 144-line .cpp):
  fixed-step `step()` = generators → immutable snapshot → per-agent
  decisions (car following with relaxation state, red/yellow lights,
  bus stops, conflict yield/stop/all-stop with feeder-lane detection,
  commitment and deadlock-break heuristics, speed-transition approach,
  courtesy for lane changers, LMRS-inspired lane-change desires with
  relaxed/informed gap acceptance) → ballistic integration
  (`v` clamped at 0 mid-step), lane-change progression with booking switch
  at progress ≥ 0.5, lane-end transitions (route or straightest successor,
  optional replanning) → optional same-lane safety clamp → finished-agent
  removal. Plus `Generator` (exponential headway, entry-gap check),
  `Detector` (front-crossing counts, class-filtered), `StopArea` dwell,
  three fidelity levels (decision interval + perception cap by distance
  to a focus point), stats counters. Determinism rests on snapshot
  decisions + seeded per-generator RNG streams.
- **C ABI** (`c_api.h/.cpp`): 14 functions — create/destroy/version/time,
  add straight lane, successor/left/right neighbour wiring, spawn (preset
  characteristics only), step, counts, agent-state query by list index.
  No builders, signals, generators, routes or conflicts exposed.

## 3. Build/test baseline (measured before conclusions)

Environment: Ubuntu Linux x86_64, GCC 15.2.0, CMake 4.5.1, 4 cores.
All build artefacts were written outside the repository
(`/tmp/opencode/rdte-build*`).

| Command | Result |
|---|---|
| `cmake -S . -B /tmp/opencode/rdte-build -DCMAKE_BUILD_TYPE=RelWithDebInfo` | exit 0 |
| `cmake --build … -j4` | exit 0 (static lib, tests, scenario, bench) |
| `ctest --test-dir … --output-on-failure` | **1/1 passed** (single CTest entry `rdte_tests`) |
| `rdte_tests` direct | **271 passed, 0 failed**, exit 0 (39 `[test]` sections; 213 `CHECK`/`CHECK_APPROX` macro sites in source, loop-expanded to 271 executed assertions) |
| `cmake … -DCMAKE_BUILD_TYPE=Debug -DRDTE_ENABLE_SANITIZERS=ON` + build + `rdte_tests` | exit 0, **271 passed, 0 failed** under ASan/UBSan |
| `rdte_scenario` (LHT signalised junction, 300 s) | exit 0; ends `spawned=86 finished=48 blocked=95`, safety interventions 0 throughout |
| `rdte_bench 200 500` (smoke) | exit 0; highway mode ≈ 3.95M agent-steps/s on this container (throughput only — see §7.4) |

Limitations of this baseline: one compiler (GCC), one platform (Linux
x86_64), no MSVC/Android/Clang verification in this audit; benchmarks were
smoke-run only per the ticket. The RDTE tree was **not** modified to make
the baseline pass.

## 4. OTS module inventory

OTS checkout: 15 Maven modules plus root `src/` doc assets. Java file
counts (main sources; test *file* counts differ where `src/test` holds
tutorials/helpers — `@Test` counts in §7.3): ots-road 331, ots-xml 243
(122 generated JAXB), ots-core 200, ots-opendrive 151 (139 generated),
ots-editor 125, ots-animation 114, ots-base 61, ots-kpi 49,
ots-animation-data 43, ots-cosim 38, ots-swing 28, ots-demo 24,
ots-web 22, ots-trafficcontrol 12, ots-cosim-0mq 2.

| Module | Role, key packages/classes (representative paths) | Relevance |
|---|---|---|
| `ots-base` | Leaf utilities: `base/geometry` (`OtsLine2d`), `base/parameters` (`ParameterTypes`, `Parameters`, constraints), collections, logger | CORE (replaced: A1/A2/A4) |
| `ots-core` | Mode-agnostic core: `core/gtu` (`Gtu`, `GtuCharacteristics`, `GtuTemplate`), `core/network` (`Network` JGraphT routing, `Link`, `Node`, `Route`), `core/dsol` (`OtsSimulator`, `OtsReplication`), `core/units/distributions` (63 files), `core/definitions/DefaultsNl`, plans/perception/geometry | CORE |
| `ots-road` | Road simulation: `road/network` (`Lane`, `CrossSectionLink.Priority`, `LaneKeepingPolicy`), `network/conflict` (`ConflictBuilder`, `DefaultConflictRule`, `BusStopConflictRule`), `gtu/tactical/{following,lmrs,pt,util}`, `gtu/perception/{categories,mental,structure}`, `gtu/generator`, `gtu/operational`, `network/{object,speed,sampling,control/rampmetering}`, `road/od` (`OdMatrix`, `OdApplier`, `SplitFraction`) | CORE |
| `ots-trafficcontrol` | Signal controllers: `FixedTimeController`, `ActuatedTrafficController`, `trafcod/TrafCod` (0.1 s rule language), `ccol/Ccol` (external CCOL process over TCP) | CORE (fixed-time) / OPTIONAL (TrafCod/CCOL) |
| `ots-kpi` | Sampling + indicators, deliberately road-free: `kpi/sampling/{Sampler,Trajectory,SpaceTimeRegion,Query}`, `kpi/interfaces/{GtuData,LaneData,LinkData}`, indicators (`MeanSpeed`, `TotalDelay`, `ConfidenceInterval`…) | CORE |
| `ots-xml` | OTS-native XML loading (JAXB): parsers `Xml/Network/Demand/Definitions/Scenario/Run/Control/Model/Od/AnimationParser`, ~70 unit-binding adapters, XSD family `ots.xsd`; calls `ConflictBuilder` at load | CORE (import) |
| `ots-opendrive` | ASAM OpenDRIVE 1.6 → OTS network: `OpenDriveParser` (`build`, static `buildConflicts`), `SegmentedCurve`, `Clothoid2dFix`, 139 generated bindings | GAME-RELEVANT (city import) |
| `ots-animation` | Drawable contracts, colourers, EGTF, graphs/contour plots | OUT-OF-SCOPE |
| `ots-animation-data` | Bridges live objects to animation data + GTU colourers/icons | OUT-OF-SCOPE |
| `ots-swing` | Desktop Swing UI (`OtsSimulationPanel`, trajectory/fundamental-diagram plots, scripts) | OUT-OF-SCOPE |
| `ots-web` | Jetty-served HTML5 animation (0 JUnit tests; `web/test` is in main sources) | OUT-OF-SCOPE |
| `ots-editor` | Visual OTS-XML editor over the XSD tree (0 tests) | OUT-OF-SCOPE |
| `ots-cosim` | Protocol-agnostic co-simulation transceiver (2026): `AbstractOtsTransceiver`, message records, modes OTS/HYBRID/EXTERNAL, `ScenarioTacticalPlanner`; adapters are unit/serialisation adapters; **no SUMO/third-party simulator adapter exists** | OUT-OF-SCOPE (protocol); concept UNDECIDED (D4) |
| `ots-cosim-0mq` | Sim0MQ-over-TCP-PAIR concrete protocol (2 files) | OUT-OF-SCOPE |
| `ots-demo` | Example models with Swing mains (`TurboRoundaboutDemo`, `FundamentalDiagramDemo`, `TrafCodDemo`, LMRS merge/weave XML…) | NOT_APPLICABLE (presentation-coupled) |

Notable absence: there is **no** `RoadBuilder`/roundabout builder, no
`NetworkRouteChoice`, no `ConflictManager`, no `LaneChangeManager`, no
`OTSLoader`, no pedestrian tactical model and no tram/train GTU type in
this checkout (grep-verified). Equivalents are documented per matrix row.

## 5. Coverage matrix

82 granular rows. The machine-readable twin is
`docs/audits/OTS_COVERAGE_MATRIX.csv` (same rows, same order, generated
from one source table so the two cannot drift; the CSV parse was
verified: 83 lines incl. header, 11 columns every row).
Status totals: IMPLEMENTED 7, PARTIAL 45, OMITTED 22, REPLACED 4,
NOT_APPLICABLE 4, UNVERIFIED 0 (unverified OTS-side details are flagged
inside rows G3/G4 instead of whole-row UNVERIFIED, as the RDTE-side
absence itself was verified).
Relevance totals: CORE 48, GAME-RELEVANT 17, OPTIONAL 15,
OUT-OF-SCOPE 2 (+REPLACED handled via Status).

| ID | Subsystem (relevance) | OTS source | RDTE source | Status | Implemented | Missing / different | Evidence | Consequence | Next action |
|---|---|---|---|---|---|---|---|---|---|
| A1 | Strong units (DJUNITS replacement) (CORE) | ots-base (external djunits 5.4.1); OTS uses .si values throughout (e.g. AbstractIdm.java) | include/rdte/units.hpp | **REPLACED** | SI value types Length/Speed/Acceleration/Duration/Angle with .si() and arithmetic | No unit-conversion registry or derived units (Density/Flow/etc.); no compile-time dimensional algebra beyond distinct types | tests: units/geometry CHECK_APPROX 36km/h=10m/s, 10m/s=36km/h | API-boundary type safety retained; dynamic unit conversion must be added by importers | Add conversions only when import formats need them (OpenDRIVE/XML units) |
| A2 | Parameter system (defaults, claimed/overridden, constraints) (CORE) | ots-base/.../base/parameters/{Parameters,ParameterSet,ParameterTypes}.java; ots-core/.../core/parameters/* | include/rdte/driver_params.hpp (DriverParams value + validate()) | **REPLACED** | All IDM/LMRS default values and main constraints (0<b0<b<bCrit, 0<Tmin<Tmax, threshold order) as per-agent values | No claimed/override precedence, no ParameterTypes registry, no stream-drawn parameter distributions (OTS LmrsFactory draws fSpeed etc. from distributions when a stream is set), no TR/LC_INFO params | tests: default params valid; b0<b validation rejected | Hidden-mutation class of bugs removed; per-GTU parameter variation must be hand-built by callers | Keep value model; add distributions as generator-level option (M3) |
| A3 | Distributions (jstats wrappers) (CORE) | ots-core/.../core/units/distributions (63 files: 30 ContinuousDist* + 30 DiscreteDist* + 2 bases); core/distributions/{ConstantSupplier,ObjectDistribution} | include/rdte/rng.hpp (uniform/exponential only) | **OMITTED** | Exponential(mean) and uniform used by generators | Normal/LogNormal/Triangular/Uniform/Discrete etc. for characteristics, headways, parameters; frequency-weighted object distributions | tests: generator spawn-count band only (180s@4s => 20..70); no distribution assertion | Cannot express OTS default variation (e.g. truck maxSpeed Normal(90,2.5)) or demand patterns | Implement small typed distribution set (Normal/LogNormal/Triangular/Discrete) on Rng streams (M3) |
| A4 | Geometry primitives (polylines, shapes, projections) (CORE) | ots-base/.../base/geometry/{OtsLine2d,OtsShape,DirectionalPolyLine,CircleShape,RectangleShape,RoundedRectangleShape,PolygonShape,OtsGeometryUtil}.java | include/rdte/geometry.hpp (Vec2, Polyline, segmentIntersection) | **PARTIAL** | Arc-length polyline with pointAt/headingAt; segment intersection used by builders | Shapes (vehicle outlines), offset curves, fractional projection, radius calculation; no curved (clothoid/arc) primitives beyond sampled Beziers | tests: polyline length 7, pointAt(5)=(3,2), intersection t=u=0.5, miss case | Adequate for lane centrelines; vehicle footprint rendering/collision needs shapes later | Add shape/offset utilities only with game-adapter need (M7) |
| A5 | Simulation kernel scheduling (DSOL DEVS, replication, warmup) (CORE) | ots-core/.../core/dsol/{OtsSimulator,OtsAnimator,OtsReplication}.java; ots-xml OtsXmlModel (warmup from <Run>, HistoryManagerDevs 10s) | src/simulation.cpp Simulation::step (fixed dt, snapshot decisions) | **REPLACED** | Deterministic fixed-step kernel with documented 6-phase ordering; pure-function signal programs | No event queue, no staggered per-agent decision times, no replications/warm-up/history; decision times quantised to global dt (OTS schedules next move at plan end, alignStep optional) | tests: generators+determinism (identical seeded trajectories); signal program colour boundaries | Game-loop determinism gained; OTS trajectory-level parity impossible by construction | Keep kernel; add warmup as runSteps convention in scenarios, replication helper later (M6) |
| A6 | Curves (Bezier cubic, flattening, clothoids) (GAME-RELEVANT) | ots-core/.../core/geometry/{BezierCubic2d,PolyLineCurve2d,CurveFlattener,Ots2dSet}.java; ots-opendrive SegmentedCurve/Clothoid2dFix | src/builders.cpp quadratic Bezier samples (6) for turn connectors; builders_roundabout.cpp tangent Beziers | **PARTIAL** | Quadratic Bezier turn/entry/exit connectors sampled to polylines | Cubic curves, clothoid-accurate OpenDRIVE geometry, curve flattening tolerances | tests: turning movements complete; roundabout routes found (completion only) | Connector geometry is approximate; import path will need real curves | Implement cubic/clothoid sampling with OpenDRIVE import (M5) |
| B1 | GTU core + characteristics + templates (CORE) | ots-core/.../core/gtu/{Gtu,GtuCharacteristics,GtuTemplate,GtuType}.java (GtuTemplate 4-arg defaults maxAcc 3.0, maxDec -8.0) | include/rdte/driver_params.hpp VehicleCharacteristics + presets (src/simulation.cpp Agent) | **PARTIAL** | Immutable-ish characteristics value (length/width/maxSpeed/type limit/accel bounds) per agent; presets for 6 classes | No templates/suppliers, no front-offset, no parent/child GTUs, no tags/history, no hierarchical type inheritance | tests: preset dimensions exact (car 4.19, truck 12, bus width 2.55, moto 2.1, bicycle 35km/h) | Sufficient for flat class model; type hierarchies (moped under bicycle) inexpressible | Flat model acceptable short-term; revisit if import needs hierarchies (M5) |
| B2 | Vehicle type definitions (DefaultsNl) (GAME-RELEVANT) | ots-core/.../core/definitions/DefaultsNl.java (ROAD_USER>PEDESTRIAN/BICYCLE>MOPED/VEHICLE>CAR/MOTORCYCLE/VAN/BUS>SCHEDULED_BUS/TRUCK/EMERGENCY_VEHICLE) | include/rdte/driver_params.hpp GtuClass {Car,Bus,Truck,Motorcycle,Bicycle,Pedestrian} + kombi preset (Bus class) | **PARTIAL** | Car/Truck/Bus/Motorcycle/Bicycle dimensions+maxSpeeds match DefaultsNl constants; kombi is RDTE preset | MOPED, VAN, EMERGENCY_VEHICLE, SCHEDULED_BUS types missing; PEDESTRIAN has NO DefaultsNl template (RDTE 0.5x0.5@6km/h is invented); truck maxSpeed is Normal(90,2.5) in OTS, constant + typeSpeedLimit 90 in RDTE | tests: preset constants asserted (incl. RDTE-invented pedestrian values, not OTS-sourced) | Zimbabwe fleet needs kombi (present) and van (absent); docs overclaim pedestrian provenance (fixed by this audit) | Add Van/Emergency presets cheaply in M3; correct provenance docs (done in audit fixes) |
| B3 | Vehicle acceleration bounding (VehicleModel.MINMAX) (CORE) | ots-road/.../road/gtu/VehicleModel.java MINMAX/NONE/MassBased; grep-verified: boundAcceleration has NO call site in LMRS flow (only getTurnRadius/isBrakingLightsOn used); effective LMRS bound is SimpleOperationalPlan a>=-100 | include/rdte/car_following.hpp boundAcceleration; applied in src/simulation.cpp (always) | **PARTIAL** | RDTE always bounds accel to [minAcceleration,maxAcceleration] per preset | Semantics differ from OTS effective behaviour: OTS LMRS accelerations are unbounded below (except -100 plan clamp and -inf guard); RDTE presets (e.g. car [-6,2.5]) change trajectories vs OTS | tests: free accel <= IDM a; no test pins bounding values in IDM+ emergency braking | RDTE is safer/more physical for a game; OTS-parity claims for hard braking are invalid | Document as deliberate deviation (audit does); optionally add NONE mode in M1 |
| B4 | VehicleModel extras (mass, inertia, turn radius) (OPTIONAL) | ots-road/.../gtu/VehicleModel.java (getTurnRadius default 2*length, MassBased) | absent | **OMITTED** | Nothing | Mass/inertia, turn-radius-based path horizon | No test (absent); LaneOperationalPlanBuilder uses getTurnRadius in OTS | Only matters for mass-based ACC research models | Omit unless ACC work starts (M6 optional) |
| B5 | Braking-light state (GAME-RELEVANT) | ots-road/.../gtu/VehicleModel.java:103-106 default rule; LaneBasedGtu.isBrakingLightsOn(time) exposed incl. to perceivers | include/rdte/car_following.hpp brakingLightsOn (unused anywhere in src/tests/examples) | **PARTIAL** | Rule formula present (threshold const 6.9444444 vs OTS 6.944) | Never computed/stored/reported by Simulation; agents expose no braking-light state for a game adapter | No test references brakingLightsOn (grep: definition only) | Game rendering of brake lights currently impossible from core state | Wire into Agent state + C ABI query in M7 (Godot contract) |
| B6 | ACC/CACC longitudinal controllers (OPTIONAL) | ots-road/.../road/gtu/control/{LinearAcc,LinearCacc,PloegAcc,PloegCacc,DelayedActuation,ControlTacticalPlanner}.java | absent | **OMITTED** | Nothing (IDM family only) | All adaptive-cruise/cooperative controllers and actuation delay | No test (absent) | Research extension only; game traffic does not need it | Omit; revisit only for AV research milestone |
| C1 | Network topology (nodes, links, cross-sections, lanes) (CORE) | ots-core network/{Network,Link,Node}.java; ots-road CrossSectionLink (ordered lanes/shoulders/stripes, Priority, LaneKeepingPolicy), Lane.java | include/rdte/network.hpp Network/Node/Lane (flat directed lane graph) | **PARTIAL** | Directed lanes with nodes, successors/predecessors, neighbours, kinds incl. Shoulder/Connector, per-lane validation | No Link/CrossSection abstraction (lanes not grouped into links/roads), no stripes/shoulders as cross-section elements in builders, no connector demand weights, lane start/end nodes not geometrically validated (by design note in validate()) | tests: validate() empty on builders; duplicate/range checks in validate() untested directly | Flat lane graph is simpler and sufficient for simulation; road-level import (OpenDRIVE) must synthesise groupings | Keep flat model; add optional link grouping metadata at import (M5) |
| C2 | Lane speed limits (per type, enforced, time-of-day) (CORE) | ots-road/.../road/network/speed/{SpeedLimit,SpeedLimits,LaneSpeedLimits}.java (per-GtuType map with parent inheritance + time-of-day schedule) | include/rdte/network.hpp Lane.speedLimit + speedLimitsByClass; src/simulation.cpp speedLimitsFor | **PARTIAL** | General limit + per-class override + enforced flag honoured in desiredSpeedFromLimits | No time-of-day schedules, no GtuType parent inheritance (flat enum), gtuType limit source is per-agent preset not lane record | tests: per-class limit (truck slows to 60 not 100); speed-limit drop transition | Time-dependent limits (school zones etc.) inexpressible | Add time-of-day only if game data needs it (UNDECIDED D6) |
| C3 | Handedness / lane-keeping policy (CORE) | ots-road LaneKeepingPolicy{KEEPRIGHT,KEEPLEFT,KEEPLANE} on CrossSectionLink; settable via LaneFactory/XML/OpenDRIVE rule=LHT, but getLaneKeepingPolicy() grep-verified to have NO callers; DefaultConflictRule hardcodes priority-to-right | include/rdte/network.hpp Handedness{Right,Left} (network-global): slowSide/overtakingSide, builder lane placement, defaultConflictPriorities mirroring, roundabout circulation | **PARTIAL** | Operational LHT: slow lane, overtaking side, lane placement, priority mirror, roundabout direction; tested in both handednesses | Network-global only (no per-link policy); OTS per-link granularity absent; no zebra/pedestrian handedness rules | tests: RHT/LHT offsets, slow lane, priority-to-side both ways, LHT junction/roundabout/lane-change/multilane/stress | RDTE exceeds OTS (whose LHT policy is inert); game-critical behaviour present and tested | Keep global handedness; per-link override only if mixed-handedness maps appear (D5) |
| C4 | Routes over network (shortest path) (CORE) | ots-core Network.getShortestRouteBetween (JGraphT Dijkstra/A* by LinkWeight LENGTH/LENGTH_NO_CONNECTORS/ASTAR); Route = validated node list | include/rdte/routing.hpp findRoute (lane-graph Dijkstra: successor length + 25m lane-change penalty) | **PARTIAL** | Shortest lane sequence start->target with class filtering; agents follow route successors | Node-based routes, multiple LinkWeights (fastest/A*), via-node routes, route caching; RDTE cost model is RDTE-invented (25m penalty) | tests: routing (endpoints, directedness, trivial route); no cost-optimality assertion vs alternative | Adequate for routing-to-destination; travel-time-optimal routing absent | Keep; add cost-model tests + fastest variant in M2 if needed |
| C5 | Route generators (fixed/probabilistic/shortest-with-connectors) (CORE) | ots-core route/{FixedRouteGenerator,ProbabilisticRouteGenerator}.java; ots-road strategical RouteGenerator.DefaultRouteGenerator (cached shortest, weighted connector choice) | absent (callers use findRoute directly; Simulation follows Agent.route or straightest successor) | **OMITTED** | Static Agent.route following + straightest-successor fallback + optional autoReplan via findRoute | Probabilistic route choice, connector-weighted destination choice, route caching | tests: route fields non-empty in junction tests (setup only) | OD-driven demand (M3) needs probabilistic routes | Add in demand milestone M3 |
| C6 | Conflict auto-generation (ConflictBuilder) (CORE) | ots-road/.../network/conflict/ConflictBuilder.java (geometry pairs, width 80% lane width, called from XML NetworkParser; buildConflictsParallel) | src/builders.cpp / builders_roundabout.cpp (builder-local segment-intersection detection between own connectors; manual addConflict) | **PARTIAL** | Crossing/merge/split detection inside RDTE-built junctions/roundabouts; pedestrian crossing registration | No general conflict generation for arbitrary user-built lane networks (e.g. C ABI lanes, imported networks need external conflicts); no conflict length/width | tests: junction conflicts non-empty; roundabout conflicts registered; validate() ranges | Imported/hand-built networks without conflicts will not yield - major import prerequisite | Generalise conflict builder for arbitrary networks (M2, prerequisite for M5) |
| C7 | Conflict types, priorities and DefaultConflictRule assignment (CORE) | ots-road conflict/{Conflict,ConflictType{CROSSING,MERGE,SPLIT},ConflictPriority{PRIORITY,YIELD,STOP,ALL_STOP,SPLIT},DefaultConflictRule,SplitConflictRule}.java | include/rdte/network.hpp Conflict/ConflictType(+PedestrianCrossing)/ConflictPriority + defaultConflictPriorities; LinkPriority mirrors CrossSectionLink.Priority incl. BusStop | **PARTIAL** | Assignment branches verified matching OTS (all-stop pair; equal/yield-stop priority-to-side; priority-vs-yieldlike) with LHT mirror | Differences: OTS throws on BusStop-BusStop and unhandled combos, RDTE silently Yield/Yield; angle normalisation (-pi,pi] vs OTS [-pi,pi] flips priority at exactly -pi; PedestrianCrossing type is RDTE-added (OTS has none) | tests: priority-to-right/left, stop-vs-priority, all-stop both (exact enum asserts); -pi/BusStop cases untested | Assignment parity good for common cases; builder merge rule (straight>turning) is RDTE-invented, not DefaultConflictRule | Pin edge cases with unit tests in M1; keep silent fallback documented |
| C8 | Conflict handling in tactical plans (yield/stop/zip/blocking) (CORE) | ots-road tactical/util/ConflictUtil.java (approachConflicts, gap acceptance, zip-merge, blocking, bus indicator TODO) + AccelerationConflicts (stateful, Blockable) | src/simulation.cpp conflict block (yield/stop/all-stop/priority, feeder detection, commitment, deadlock-break, clearance formula) | **PARTIAL** | Yield-before-box, stop-first-time, all-stop earliest-waiter, committed-vehicle proceeds, cyclic deadlock break; all-stop/yield/priority junction tests complete with 0 interventions | Heuristic thresholds (150m gate, 30-80m window, clearance 0.5+w/2+w2/2) are RDTE-invented with no OTS parameters or reference values; no zip-merge, no blocking-GTU mechanics, no indicator logic | tests: priority road ordering (NS after EW), all-stop completion, opposing-turn deadlock regression, stress junction - completion/no-overlap only | Behaviour plausible and robust in tested scenarios; quantitative parity with OTS conflict behaviour unproven and currently unprovable (no reference) | Add quantitative conflict tests (stop positions, delays) in M2; do not claim OTS parity |
| C9 | Bus-stop conflict rule (departure priority) (OPTIONAL) | ots-road conflict/BusStopConflictRule.java (bus priority iff LEFT indicator; selected by ConflictBuilder when exactly one BUS_STOP link); CrossSectionLink.Priority.BUS_STOP | include/rdte/network.hpp LinkPriority::BusStop exists; no rule, no departure priority (bus dwell blocks lane) | **OMITTED** | Enum value only | Whole rule + indicator-based departure | No test (absent); ARCHITECTURE.md already notes absence | Buses departing stops will block traffic (correct-ish but no priority) | Add with PT work in M4 if needed |
| C10 | Detectors (CORE) | ots-road network/object/detector/{LoopDetector(mean/harmonic speed, occupancy, passages, platoon sizes),ReportingDetector,SinkDetector,TrafficLightDetector}.java | src/simulation.cpp Detector (front-crossing count, class filter) | **PARTIAL** | Passage counts per lane position with class filter, counted on booked lane during integration | No speed/occupancy/platoon measurements, no reporting/sink/traffic-light detectors, lane-change crossings counted under booking rules only | tests: detectors exact counts incl. truck-only filter | Counts suffice for game scripting; traffic-engineering measurement needs more | Extend measurements in KPI milestone M6 |
| C11 | Traffic lights + fixed-time control (CORE) | ots-road network/object/trafficlight/{TrafficLight,TrafficLightColor{RED,YELLOW,GREEN,PREGREEN,BLACK}}.java; ots-trafficcontrol FixedTimeController (cycle/offset/signal groups, preGreen) | include/rdte/traffic_control.hpp SignalProgram (pure time function) + TrafficLight (manual override, allowTurnOnRed); simulation red/yellow handling | **PARTIAL** | Programmes as pure functions of time (deterministic), manual override, red-stop and yellow dilemma (stop iff 0.5v^2/(d-s0)<=bCrit), turn-on-red by successor heading heuristic | No signal groups/controllers, no pre-green semantics in decisions (enum exists, treated as proceed), no detector-actuated logic, dilemma rule simpler than OTS TrafficLightUtil, turn-on-red rule RDTE-invented (heading change >0.5rad) | tests: program colours at boundaries; red stop/go; turn-on-red (turn proceeds, straight held); signalised junction ordering | Fixed-time game junctions work; actuated control absent | Keep simple programmes; actuated control only via external manual override (documented contract) |
| C12 | Actuated signal control (TrafCod, CCOL) (OPTIONAL) | ots-trafficcontrol/{trafcod/TrafCod.java (0.1s rule interpreter),ccol/Ccol.java (external CCOL process over TCP 4321)} | absent (manualColor override is the only external control hook) | **OMITTED** | Manual colour override per light | Language interpreter, external process protocol, detector-driven control | No test (absent); demo TrafCodDemo2 exists in OTS | Research/transport-planning feature; game can drive lights via override | Omit; override hook is the native replacement (documented) |
| C13 | Ramp metering (ALINEA/RWS) (OPTIONAL) | ots-road network/control/rampmetering/{RampMetering,AlineaSwitch,RwsSwitch,CycleTimeLightController}.java (cycle=1/(capacity-flow), max 15s) | absent | **OMITTED** | Nothing | Whole subsystem | No test (absent) | Freeway management feature; not needed for first game releases | Omit (future OPTIONAL) |
| C14 | Lane-based objects (bus stops, distractions, speed bumps) (GAME-RELEVANT) | ots-road network/object/{BusStop,LaneBasedObject,LocalDistraction,RoadSideDistraction,SpeedBump}.java | include/rdte/simulation.hpp StopArea (dwell only) | **PARTIAL** | Bus/kombi stop dwell with class filter, once per agent | No BusStop object model (lines, names), no distractions (driver attention), no speed bumps | tests: kombi dwell >=6s, served flag, car unaffected at bus-only stop | Stop behaviour present at game fidelity; scheduled PT absent (see I4) | Extend in PT milestone M4 |
| D1 | IDM car following (CORE) | ots-road tactical/following/{AbstractIdm,Idm}.java | include/rdte/car_following.hpp followingAccelerationEx (Idm branch); idmFreeTerm | **IMPLEMENTED** | Free term a(1-(v/v0)^delta) floored -b0; interaction -a(s*/s)^2 added; s*=max(s0, s_des+v'dv/(2sqrt(ab))); non-positive gap -inf | Zero-desired-speed handling differs (RDTE stopped=>0 vs OTS NaN=>-b0, deliberate limit); verified formula-identical otherwise | tests: analytic exact (free accel at 0 = a=1.25; free-term floor -0.5; IDM equilibrium exact value; -inf gap) | Core parity established analytically | Add v0=0 edge test in M1 to pin deliberate deviation |
| D2 | IDM+ car following (OTS default) (CORE) | ots-road tactical/following/IdmPlus.java (aInt=a(1-(s*/s)^2); min(aFree,aInt)) | include/rdte/car_following.hpp IdmPlus branch (default kind) | **IMPLEMENTED** | Formula verified identical incl. dynamic headway and kappa semantics | None known within formula; interaction with bounding (B3) and scheduling (A5) differs from OTS system-level | tests: IDM+ equilibrium accel 0 exact; close-leader braking exact; platoon gap band 20-35m behavioural | Default model parity at formula level | Keep; add multi-step OTS-equivalence scenario test if OTS outputs obtainable (M1) |
| D3 | IDM+multi (multi-leader anticipation) (CORE) | ots-road tactical/following/IdmPlusMulti.java (i-scaled headway, cumulative lengths, nLeaders default 2) | include/rdte/car_following.hpp IdmPlusMulti branch + leaderChain collect=nLeaders | **PARTIAL** | Formula implemented incl. cumulative-length effective distance; simulation collects N leaders across lane boundaries | OTS processes leaders from perception iterable (branch-aware); RDTE single-path leaders only; mid-chain non-positive effective distance guard differs (RDTE -inf vs OTS unguarded division) | tests: only inequality aM<=aSingle analytic; variant integration smoke (settles near leader speed) | Anticipation present; quantitative evidence weakest of the three models | Add exact multi-leader analytic cases in M1 |
| D4 | Desired-speed model (CORE) | ots-road AbstractIdm.IdmDesiredSpeedModel (lines 238-273): GTU-type-limit presence discards computed speed and falls through to 130km/h*fSpeed (contradicts its javadoc) | include/rdte/car_following.hpp desiredSpeedFromLimits (min of all applicable limits, capped by maxVehicleSpeed) | **PARTIAL** | Lane-only, enforced-factor capping, no-limit 130*fSpeed, max-vehicle cap all match OTS | Deliberate deviation: both-limits and GTU-only cases return min(limits) in RDTE vs 130km/h fallthrough in OTS (masked in OTS when truck maxSpeed==type limit) | tests: no-limit 130; vehicle-max cap; enforced 60; soft 78 - both-limits case NOT tested | RDTE follows OTS javadoc intent, not OTS code; any parity claim must disclose this | Pin both-limits behaviour with test + docs (M1); decision recorded D1 |
| D5 | Desired-headway model (modular) (CORE) | ots-road AbstractIdm.IdmDesiredHeadwayModel s0+vT; DesiredHeadwayModel/DesiredSpeedModel interfaces + factories | include/rdte/car_following.hpp desiredHeadway fixed formula; CarFollowingConfig selects kind/relaxation/gap only | **PARTIAL** | Default headway model formula exact | No pluggable headway/speed models or factories (OTS modularity) | tests: desiredHeadway 3+10*1.2=15 exact | Extension point absent; game does not need it yet | Omit factories; keep config enums |
| D6 | Car-following dispatch guards (CORE) | ots-road AbstractCarFollowingModel.java:71-85 (first leader distance<=0 => -inf) | include/rdte/car_following.hpp followingAccelerationEx first-gap guard | **IMPLEMENTED** | Same guard, same -inf result (then RDTE bounds by vehicle capability, see B3) | None | tests: non-positive gap => -inf exact | Parity | None |
| D7 | CarFollowingUtil helpers (stop, constant stop, approach target speed, follow-single) (CORE) | ots-road tactical/util/CarFollowingUtil.java (stop=follow zero-speed leader; constantAccelerationStop=-0.5v^2/(d-s0); approachTargetSpeed virtual vehicle vTar^2/v at d+headway(vVirt); freeAcceleration quirk passes context speed) | include/rdte/car_following.hpp stopAcceleration/constantAccelerationStop/approachTargetSpeed; used in simulation.cpp (stop, approach) | **PARTIAL** | stopAcceleration and approachTargetSpeed formulas match and are wired (lights, conflicts, stops, speed transitions) | constantAccelerationStop implemented+tested but unused in simulation; OTS freeAcceleration speed-arg quirk not reproduced (RDTE has no equivalent API) | tests: constant stop exact -1.0; approachTargetSpeed sign-only checks | Utilities available; approach braking strength unquantified by tests | Add approachTargetSpeed quantitative test in M1 |
| D8 | Constant/shape acceleration utilities and deviation (OPTIONAL) | ots-road tactical/util/DeviationUtil.java; operational Segments (drifting thresholds 0.001) | absent (integration clamps v>=0 mid-step) | **OMITTED** | Mid-step zero-crossing ballistic clamp (travel=v^2/2/a/) | Random deviation of lane-change duration/path; drifting collapse | No test (absent) | Minor trajectory differences at crawl speeds | Omit |
| E1 | Relaxation DYNAMIC (formula, init, decay) (CORE) | ots-road tactical/util/lmrs/Relaxation.java DYNAMIC (requiredRelaxationLevel L156-185; init k=max(kCur,min(kReq,1)); relax ratio DT/TAU) | include/rdte/car_following.hpp requiredRelaxationLevel/isSafeGap; src/simulation.cpp relaxation block | **PARTIAL** | Formula transcription exact (incl. +inf for gap<s0, degenerate branch); init and decay equations match | Timing differs: OTS relax() called only when no lane change initiated that step (LmrsUtil:233) and init also on EGO_LANE_CHANGE; RDTE relaxes every deciding step and never on ego lane change | tests: k_req exact at equilibrium=0, standstill=0, gap<s0=inf; dynamics over time untested | Kernel parity; system-level relaxation trajectories will diverge after lane changes | Align call timing + add dynamics test in M1 |
| E2 | Relaxation LMRS / STATIC (headway interpolation) (CORE) | ots-road Relaxation.HeadwayRelaxation (LMRS: r*Tmin+(1-r)*Tmax; STATIC: (1-r)*Tmax; init from leader/ego DLC desire) | include/rdte/car_following.hpp interpolatedHeadway; simulation init with desire 0 | **PARTIAL** | Interpolation formulas exact | Init deviation: RDTE always T=Tmax (desire 0) on new leader; OTS uses leader's lane-change desire (NEW_LEADER) or ego desire (EGO_LANE_CHANGE) | tests: variant integration smoke only - cannot detect init deviation | Non-default configs follow with larger headway than OTS after leader changes | Implement DLC-based init in M1 (needs desire plumbing) |
| E3 | Gap acceptance RELAXED (CORE) | ots-road tactical/util/lmrs/GapAcceptance.java RELAXED (leader+follower isSafeGap at k=desire + second-lane-changer term L248-272); factory default | src/simulation.cpp relaxed branch (Dynamic only): leader+follower isSafeGap(k=desire), alongside veto | **PARTIAL** | Leader/follower checks and alongside veto match | Missing second-lane-changer check (vehicles two lanes away changing into target lane); OTS throws for headway relaxations, RDTE config silently combines kinds outside simulation guard | tests: isSafeGap exact cases; no lane-change gap-edge integration assertion | Cut-ins from two lanes away can be mispredicted in dense multilane traffic | Add second-lane check when perception supports it (M2) |
| E4 | Gap acceptance INFORMED (CORE) | ots-road GapAcceptance.INFORMED (threshold -b*desire; ego/follower synchronizationAcceleration + second-lane term); EGO_HEADWAY variant overrides follower TMAX with ego TMAX | src/simulation.cpp informed branch (threshold -b*desire, sync accel both sides) | **PARTIAL** | Threshold and ego/follower sync checks match | Missing second-lane term; synchronization kappa deviation (F2/E6 note) alters sync accelerations under Dynamic; EGO_HEADWAY variant omitted | tests: config-variant integration smoke (informed) - no threshold-edge assertion | Same dense-traffic blind spot as E3 | Fix kappa (M1), second-lane (M2), EGO_HEADWAY optional (M6) |
| E5 | Synchronization (gap alignment before lane change) (CORE) | ots-road tactical/util/lmrs/Synchronization.java (PASSIVE/PASSIVE_MOVING/ALIGN_GAP/ALIGN_GAP_MOVING factory default; CREEP_SPEED 9km/h; merge distance; urgency-bounded decel -bUrg) | include/rdte/car_following.hpp synchronizationAcceleration (util only, used for gap/courtesy); no sync state in following | **PARTIAL** | Sync-acceleration utility exists with relaxed-T semantics | No synchronization state machine: no creep-speed gating, no merge-distance logic, no gap-middle alignment, no urgency decel bound; kappa forced 0 under Dynamic whereas OTS setRelaxation leaves claimed kappa in effect (javadoc: only T relaxed, kappa NOT reset) | tests: informed-gap variant smoke; courtesy exercised only via completion in overtake tests | Lane-change preparation behaviour approximated; sync decel values differ from OTS when kappa>0 | Fix kappa semantics (M1); full sync states only if M2 fidelity work warrants |
| E6 | Cooperation / courtesy for lane changers (CORE) | ots-road tactical/util/lmrs/Cooperation.java (NONE/PASSIVE/PASSIVE_MOVING default; desire>=dCoop; decel floor -urgency*bUrg, bUrg=b if urgency>=dCoop else b0) | src/simulation.cpp courtesy block (snapshot changers targeting ego lane, desire>=dCoop, sync accel to changer rear) | **PARTIAL** | Desire>=dCoop gating and following-the-changer idea present | No urgency (hence no -urgency*bUrg floor/b0 cap), no creep gate (PASSIVE_MOVING), changers considered only from immediate neighbour lane booking | tests: overtake completion/no-intervention (courtesy not isolated) | Courtesy braking can be stronger than OTS (no b0 floor) - safer but different | Add urgency with incentive rework (M2) |
| F1 | Incentive: Route (mandatory) (CORE) | ots-road tactical/lmrs/IncentiveRoute.java (getDesireToLeave max(1-x/(n*x0),1-(x/v)/(n*t0)); n=lane changes required; cross-lane arbitration incl. negative blocking desires) | src/simulation.cpp route desire (n=1, x=to lane end, routeNext detection) | **PARTIAL** | Kernel formula exact with x0=295m, t0=43s defaults | n>1 mandatory sequences, legal-change-point distances, negative blocking desires and desire arbitration absent; detection via successor-of-target heuristic | tests: turning/multilane routes complete; no desire-value assertion | 3+ lane mandatory moves rely on step-by-step routing; late mandatory changes possible | Implement n-based desire with lane-structure info in M2 |
| F2 | Incentive: SpeedWithCourtesy (CORE) | ots-road tactical/lmrs/IncentiveSpeedWithCourtesy.java (perceived speeds via TrafficPerception.getSpeed(lane,vDesired); aGain unclamped; congestion asymmetry on RIGHT only) | src/simulation.cpp speed desire (impeded-gated; aGain clamped; asymmetry generalised to slow side) | **PARTIAL** | aGain form, vGain scaling, congestion asymmetry intent (handedness-generalised is deliberate) | Deviation: RDTE gates on current leader slower than desired-0.5 (OTS has no gate - unimpeded vehicles still desire faster adjacent lane); vTarget fallback and anticipation-speed courtesy differ; aGain clamp differs | tests: overtake both handednesses (direction+completion); no desire magnitude assertion | Overtaking works; speed-seeking lane changes at limit differentials differ from OTS | Remove/justify gate with test in M2 (decision D3) |
| F3 | Incentive: Speed (plain) (OPTIONAL) | ots-road tactical/lmrs/IncentiveSpeed.java - stub always returns (0,0), not wired in factory | absent | **NOT_APPLICABLE** | Nothing needed | Nothing (OTS itself is a stub) | n/a (verified stub in source) | No consequence | Omit permanently |
| F4 | Incentive: Keep (keep-right/left) (GAME-RELEVANT) | ots-road tactical/lmrs/IncentiveKeep.java (returns (0,dFree) unless speed-incentive/mandatory blocks or no regular lane) | src/simulation.cpp stay-on-slow-lane return desire 0.7 under conditions | **PARTIAL** | Return-to-slow-lane desire exists and is handedness-aware | Value/mechanism differ (0.7 constant vs dFree=0.365 gated); OTS checks competing desires | tests: overtake return implicit (completion); no desire assertion | Lane discipline present at game fidelity | Align value/gating in M2 incentive rework |
| F5 | Incentive: StayOnSlowLanes (GAME-RELEVANT) | ots-road tactical/lmrs/IncentiveStayOnSlowLanes.java (route-urgency walk to slowest lane; -1 block fast side; dFree/dSync slow side by congestion); factory default OFF (incentiveStayRight) | src/simulation.cpp returnDesire (not-overtaking + slow-lane-ok conditions) | **PARTIAL** | Intent (end up on slow lane unless route/overtaking says otherwise) implemented | Algorithm entirely different (no urgency walk); congestion-dependent dFree/dSync absent | tests: multilane junction lane-specific movements complete | Trucks/buses confined via maxLanesFromSlowSide instead | Fold into M2 incentive rework; decide keep-right vs stay-on-slow (D3) |
| F6 | Incentive: Queue (OPTIONAL) | ots-road tactical/lmrs/IncentiveQueue.java (desire from follow-accel difference when intersection/lights/conflicts ahead); factory OFF | absent | **OMITTED** | Nothing | Queue-jumping lane changes near junctions/signals | No test (absent) | OPTIONAL behavioural richness | Omit unless M2 fidelity goal requires |
| F7 | Incentive: Courtesy (incentive-level) (OPTIONAL) | ots-road tactical/lmrs/IncentiveCourtesy.java (desire from others' follow accel, socio scaling, negative 2nd-lane terms); factory OFF | absent (cooperation-acceleration courtesy exists, see E6) | **OMITTED** | Nothing at desire level | Desire-level courtesy incl. negative contributions | No test (absent) | Minor lane-change eagerness differences | Omit unless M2 |
| F8 | Incentives: SocioSpeed / Tailgating / SocioDesiredSpeed (OPTIONAL) | ots-road lmrs/IncentiveSocioSpeed.java, util/lmrs/Tailgating.java (rho pressure), lmrs/SocioDesiredSpeed.java (desired speed += rho*socio*vGain, no re-cap); factory OFF defaults | absent (socio param stored, multiplies speed desire only) | **OMITTED** | socio factor multiplies speed desire (partial) | Social-pressure mechanisms entirely absent | No test (absent) | Human-factors research feature | Omit |
| F9 | Incentive: GetInLane (OPTIONAL) | ots-road tactical/lmrs/IncentiveGetInLane.java (socio*max(0,1-vAdjMin/vCong) toward lane with more remaining distance); factory OFF | absent | **OMITTED** | Nothing | Early lane positioning for lane drops | No test (absent) | Lane-drop anticipation relies on route incentive only | Omit or fold into F1 rework (M2) |
| F10 | Incentive: RouteCourtesy (stateful) (OPTIONAL) | ots-road tactical/lmrs/IncentiveRouteCourtesy.java (courtesy lane-change info, per-GTU state via LANE_CHANGE_EVENT, v/vCong scaling); factory ON | absent | **OMITTED** | Nothing | Courtesy-assisted mandatory changes (others move to let you in) | No test (absent) | Mandatory changes in dense traffic harder than OTS | Consider in M2 if dense mandatory tests fail |
| F11 | Incentive: BusStop + AccelerationBusStop + BusSchedule (GAME-RELEVANT) | ots-road lmrs/{IncentiveBusStop,AccelerationBusStop}.java (STOP_DISTANCE 15m; dwell+forceSchedule departure) + tactical/pt/BusSchedule.java; NOT wired in LmrsFactory.create (custom planners only) | src/simulation.cpp StopArea dwell (stop at line via IDM stop, dwellSec, once per agent); no schedules/lines | **PARTIAL** | Stop-and-dwell for allowed classes present and tested | No line schedules, no departure-time forcing, no perception category; RDTE triggers dwell when speed<0.05 within s0+1.5m of stop line vs OTS 15m+speed==0 | tests: kombi stop (dwell>=6s, served, departs, follower waits, car unaffected) | Game-level kombi stops work; scheduled PT does not exist in either default | Schedules only if game/transport use-case demands (M4, UNDECIDED) |
| F12 | Desire/Urgency aggregation (CORE) | ots-road AbstractIncentivesTacticalPlanner + LmrsUtil.getLaneChangeUrgency (mandatory=max/.//side, voluntary=sum, thetaV scaling, lambda_v, urgency=clamp(mandatory,[0,desire])) | src/simulation.cpp (per-side max of route/speed/return; no urgency, no thetaV/lambda_v) | **OMITTED** | Per-side max combination only | Aggregation algebra, negative desires, urgency state (used by cooperation/sync/cancel in OTS) | tests: none isolate aggregation | Multiple weak desires cannot sum to a lane change in RDTE; urgency-gated behaviours impossible | Implement aggregation+urgency in M2 (core fidelity milestone) |
| F13 | Lane-change initiation thresholds & continuation (CORE) | ots-road LmrsUtil.determinePlan (initiate at desire>=dFree, left wins ties; consideredDesire=1.0 if already changing same direction; dSync gates sync, dCoop gates indicator) | src/simulation.cpp initiation (desire>=dFree, larger side wins (left checked first via >), gap acceptance) | **PARTIAL** | dFree initiation threshold present with OTS default 0.365 | No continuation leniency (desire=1 while changing), no sync/indicator states, dSync unused in decisions | tests: overtake initiation observed (sawChanging); no threshold-edge test | Lane changes may flicker near threshold vs OTS | Add continuation rule in M1/M2 |
| F14 | Lane-change accept checks beyond gap (CORE) | ots-road LmrsUtil.acceptLaneChange (legal possibility>0, conflict/light decel <-bCrit rejects, parallel merge <10m rejects, partial overlap rejects, 2nd-lane cut-in <-B rejects) | src/simulation.cpp (legal neighbour + alongside veto + gap acceptance only) | **PARTIAL** | Core gap checks present | Five additional OTS rejection checks absent | tests: no rejection-path test (e.g. alongside veto untested in isolation) | Initiations near junctions/lights less guarded than OTS | Port checks that need only existing perception in M2 |
| F15 | Lane-change cancellation (CORE) | ots-road: no explicit cancel; later step desire<dFree/gap fail => plan direction NONE, path recomputed (EDGE curves back) | src/simulation.cpp (explicit cancel before edge if vehicle alongside in target) | **PARTIAL** | Pre-edge cancellation exists (different mechanism) | Post-edge abort, desire-drop cancellation absent; alongside definition via mapped positions | tests: none isolate cancellation | Erratic target traffic can trap changer until edge | Add desire-drop cancel in M2 |
| F16 | Lane bookkeeping policies (START/EDGE/INSTANT/...) (GAME-RELEVANT) | ots-road gtu/LaneBookkeeping.java {INSTANT,START(default),EDGE,START_AND_EDGE,EDGE_INFORMED,START_AND_EDGE_INFORMED}, START_THRESHOLD 5km/h | src/simulation.cpp edge-at-0.5 booking switch; lateral position smoothstep(progress) for rendering queries only | **PARTIAL** | Edge-like booking with progress interpolation (between OTS START and EDGE) | No policy choice; low-speed START_AND_EDGE deadlock avoidance absent (START_THRESHOLD logic); INSTANT absent | tests: lane-change completion both handednesses; low-speed dense LC untested | Dense low-speed lane changes are the known OTS deadlock regime | Implement START_AND_EDGE low-speed variant in M2 (game-relevant) |
| G1 | Lane-structure reachability & branch leaders (CORE) | ots-road perception/structure/LaneStructure.java (LaneRecord graph, BFS downstream/upstream/lateral, Reachability REACHABLE vs ALL_BRANCHES, Provenance) | src/simulation.cpp leaderChain (single route/straightest path) + mappedS neighbour mapping | **PARTIAL** | Leaders across lane ends along chosen path; binary-search follower/alongside in immediate neighbour lane | Branch leaders invisible; mappedS distorts gaps when lane lengths differ; no upstream/follower search across branches; no provenance | tests: cross-lane-boundary following regression (gap band); branch case untested | Forks/merges perception is the largest known fidelity gap vs OTS | Branch-aware leader search is M2 core work |
| G2 | Perception categories (Neighbour/Traffic/Infrastructure/Intersection/BusStop) (CORE) | ots-road gtu/perception/categories/* (Direct* + AnticipationTraffic as factory default wiring in DefaultLmrsPerceptionFactory) | src/simulation.cpp snapshot queries (leaderChain/followerInLane/alongsideInLane + conflict/light/stop scans) | **PARTIAL** | Functional equivalents for leader/follower/alongside/infrastructure needs of current models | No category abstraction; traffic anticipation speed (getSpeed with courtesy inclusions) approximated by leader speeds/desired fallback rules in incentives | tests: car-following/platoon integration (behavioural) | Sufficient for current models; incentive fidelity limited (F2) | Keep snapshot design; add anticipation speed only with F12 rework |
| G3 | Mental perception (Fuller/Sum/AR/Channel, adaptations, SDM distractions) (OPTIONAL) | ots-road perception/mental/** (Fuller TS=TD/TC, ArFuller alpha0.8/beta0.6, ChannelFuller tau 0.32-1.19s, adaptations; SDM StochasticDistractionModel) | absent | **OMITTED** | Nothing (direct snapshot state, no perception error/delay) | Entire human-factors layer | No test (absent); OTS Estimation/Anticipation/Channel update formulas UNVERIFIED in this audit (subagent flags) | Research-only per current audit; note OTS default FullerImplementation.NONE in LmrsFactory field (CLI default string differs - flagged) | Omit; record as OPTIONAL research (D4) |
| G4 | Estimation & anticipation of perceived objects (OPTIONAL) | ots-road perception/categories/neighbors/{Estimation,Anticipation}.java (FactorEstimation, CONSTANT_SPEED extrapolation over reaction time TR=0.5s); formulas not traced in this audit | absent | **OMITTED** | Nothing (exact snapshot speeds/positions) | Perception error and reaction-time extrapolation | No test (absent); OTS formulas UNVERIFIED | No effect on default OTS wiring (NONE defaults) | Omit with G3 |
| H1 | Operational plans & ballistic segments (CORE) | ots-road operational/LaneOperationalPlanBuilder + core SegmentsSingle (v*dt+0.5a*dt^2, split at standstill, drifting collapse); DSOL schedules move at plan end | src/simulation.cpp ballistic integration with mid-step zero clamp; lane transitions inside step | **REPLACED** | Same analytic kernel per step | Global fixed-step quantisation vs OTS per-agent event-scheduled plans; no segment splitting at lane edges within a step (lane-end teleport to successor with excess carry) | tests: free acceleration, braking-to-standstill bands | Kernel parity, trajectory parity not expected | Keep; document (done) |
| H2 | Strategical planning (route following) (CORE) | ots-road gtu/strategical/LaneBasedStrategicalRoutePlanner.java (route or shortest path to destination; nextLink follows route) | src/simulation.cpp navigationSuccessor (route successor else straightest) + optional autoReplan (findRoute at lane end when off-route) | **PARTIAL** | Route following and straightest fallback; optional replanning | No destination-based strategical planner object; replanning only at lane ends when autoReplan on; straightest-successor is RDTE fallback | tests: junction/roundabout completion via routes; autoReplan untested | Adequate for scripted routes | Test autoReplan in M2 |
| I1 | Motorised road users (car/bus/truck/motorcycle generic behaviour) (GAME-RELEVANT) | ots-road LaneBasedGtu + LmrsFactory default GTU list CAR,TRUCK (others opt-in); DefaultsNl dimensions | include/rdte/driver_params.hpp presets; src/simulation.cpp uniform machinery per class params | **PARTIAL** | All classes drive through junctions/lane changes with per-class params and lane restrictions; mixed-traffic test | Per-class tactical specialisation absent (OTS also mostly generic - parity of approach); acceleration bounds are RDTE presets not OTS template defaults (3.0/-8.0) | tests: mixed traffic (cars/kombis/trucks/motorcycles, laneChanges>0, no overlaps) | Playable mixed traffic present | Add van/emergency presets (B2) in M3 |
| I2 | Pedestrians (GAME-RELEVANT) | ots-core/road: PEDESTRIAN type only, NO template, NO pedestrian tactical model (grep-verified); generic LaneBasedGtu if added | include/rdte/driver_params.hpp pedestrianCharacteristics; simulation IDM on footpath lanes; builders_roundabout addPedestrianCrossing | **PARTIAL** | Pedestrians follow/walk lanes, cross via registered conflict, vehicles yield | No OTS pedestrian behaviour to match (OTS also generic); RDTE crossing interaction single-conflict only; no walking areas/desire lines/kerb behaviour | tests: pedestrians on footpath (non-overlap, car rejected); pedestrian crossing (car never enters while inside, stops) | Crossing scenario works; pedestrian realism is game-layer concern | Improve crossing priority rules in M4 if game needs |
| I3 | Bicycles and mopeds (GAME-RELEVANT) | ots-road BICYCLE (1.9x0.6@35) + MOPED inherits; no bicycle-specific behaviour (grep: no abreast/overtake logic) | bicycleCharacteristics (mayChangeLane=false, slow-lane confined); no moped class | **PARTIAL** | Bicycle preset + slow-lane confinement | Moped type missing; no bicycle interactions beyond generic following | tests: bicycles on footpath lane in class test (non-overlap) | Adequate for game ambient bicycles | Add moped preset with B2 (M3) cheap |
| I4 | Public transport scheduled operations (GAME-RELEVANT) | ots-road tactical/pt/BusSchedule.java + network/object/BusStop.java (lines, departure/dwell/forceSchedule, actual-departure tracking); not in default LmrsFactory wiring | absent (StopArea dwell only, see F11/C14) | **OMITTED** | Dwell-only stops (F11) | Schedules, lines, departure priority, passenger model | tests: kombi dwell only | Scheduled bus gameplay absent in both defaults; RDTE combinable via manual light-like overrides later | UNDECIDED D7: only if Red Dust needs scheduled transit |
| J1 | GTU generators & headway distributions (CORE) | ots-road gtu/generator/{LaneBasedGtuGenerator,GtuSpawner,Injections}.java; headway/{HeadwayGenerator exponential,ArrivalsHeadwayGenerator CONSTANT/EXPONENTIAL/UNIFORM/TRIANGULAR/TRI_EXP/LOGNORMAL over DemandPattern} | src/simulation.cpp Generator (exponential mean headway, per-generator Rng stream, entry-gap check) | **PARTIAL** | Exponential-headway spawning with deterministic streams and blocked-retry | No demand patterns (time-varying), no other headway distributions, no platoon/injection helpers, spawn speed/characteristics fixed per generator | tests: spawn count band; determinism exact | Static demand only | Add headway distributions + demand patterns in M3 |
| J2 | Spawn room/gap checkers (CORE) | ots-road generator RoomChecker impls CfRoomChecker/CfBaRoomChecker/TtcRoomChecker (car-following-based, ballistic, time-to-collision) | src/simulation.cpp entryGapFree (stopping distance v^2/(2b)+s0 at spawn speed) | **PARTIAL** | Safety-equivalent gap (arguably stricter, documented) | No TTC/ballistic variants; follower-behind check uses requiredGap symmetrically | tests: generator blocked attempts counted (scenario: blocked=95) | Preventing spawn-overshoot explicitly handled | Keep; add TTC variant only if M3 demand work needs |
| J3 | Characteristics generators (templates/distributions/OD-drawn) (CORE) | ots-road generator/characteristics/{LaneBasedGtuTemplate,LaneBasedGtuTemplateDistribution,LaneBasedGtuCharacteristicsGeneratorOd,Default...Od}.java | absent (fixed preset per Generator/AgentSpec) | **OMITTED** | Nothing | Randomised vehicle dimensions/speeds/params per spawn | No test (absent) | Fleet heterogeneity limited to class presets | Add template distributions in M3 (with A3) |
| J4 | OD demand (matrices, demand patterns, split fractions) (CORE) | ots-road od/{OdMatrix,OdApplier,SplitFraction,DemandPattern,Interpolation}.java (origin/destination Node x Category x time-varying demand) | absent | **OMITTED** | Nothing (scripted Generators only) | Entire OD demand system | No test (absent) | Transport-planning demand inexpressible; game spawns by script | M3 if reusable-engine demand required; game may not need (D8) |
| J5 | Route choice & assignment (CORE) | ots-road: DefaultRouteGenerator shortest-by-LinkWeight + weighted connectors; SplitFraction destination choice; core ProbabilisticRouteGenerator | include/rdte/routing.hpp single Dijkstra; Agent.route fixed at spawn | **PARTIAL** | Deterministic shortest (length) routes | No stochastic/OD assignment, no equilibrium, probabilistic choice absent | tests: routing smoke only | Same gap as J4/C5 | Bundle with M3 |
| K1 | Replication, warmup, history management (CORE) | ots-core OtsReplication (warmup+runLength from XML <Run>), HistoryManagerDevs (10s cleanup) | absent (runSteps/runUntil only) | **OMITTED** | Manual warmup via runSteps convention | Replications, warm-up statistics handling, historical series | No test (absent) | Statistical experiments must be hand-rolled | Add replication helper in M6 (cheap) |
| K2 | KPI sampling & indicators (CORE) | ots-kpi sampling/{Sampler,Trajectory,SpaceTimeRegion,Query}.java + indicator/{MeanSpeed,MeanDensity,MeanIntensity,TotalTravelTime,TotalDelay,TotalNumberOfStops,MeanTripLength,PersistentStatistic,ConfidenceInterval}.java; ots-road RoadSampler + extended data (TTC, reaction time, task demand...) | src/simulation.cpp SimulationStats counters + Detector counts | **PARTIAL** | Spawned/finished/lane-changes/safety/blocked counters; detector passages | Trajectory sampling, space-time regions, indicators, confidence intervals, extended per-GTU data | tests: detector counts exact; stats asserted in scenarios (finished/spawned/laneChanges) | Basic game telemetry only | Indicator layer in M6 if research use pursued |
| K3 | Multi-level fidelity (RDTE-native; no OTS equivalent) (GAME-RELEVANT) | No OTS equivalent (OTS scales cost via perception/mental models, not agent fidelity tiers) | include/rdte/simulation.hpp FidelitySettings; src/simulation.cpp focus-distance tiers (decision interval + perception cap, voluntary LC off at Low) | **IMPLEMENTED** | High/Medium/Low tiers by focus distance with held acceleration between decisions | No OTS semantics to match; Low tier still runs conflict/light checks at decision steps only (stale accel between) - untested for safety margin | tests: fidelity (far agent Low, still follows, 0 interventions) - smoke only | Game scaling hook present; needs decision-skip correctness test | Add fidelity-staleness test in M2 |
| K4 | Safety clamp (RDTE-native) (GAME-RELEVANT) | No OTS equivalent (OTS prevents overlaps behaviourally; LaneBookkeeping START_AND_EDGE trades overlaps at low speed) | src/simulation.cpp safety clamp (front-to-back same-lane overlap resolution + counter) | **IMPLEMENTED** | Overlap resolution + stats counter as regression signal | Can mask model bugs if interventions>0 go unnoticed by users | tests: safetyInterventions==0 asserted in ~15 scenarios; scenario example prints 0 | Game robustness net; counter makes misuse visible | Keep; warn in docs when >0 (already counter) |
| K5 | C ABI boundary (RDTE-native) (GAME-RELEVANT) | No OTS equivalent (Java API + Sim0MQ protocol in ots-cosim) | include/rdte/c_api.h + src/c_api.cpp (14 functions) | **IMPLEMENTED** | Create/step/spawn/query subset with null-safety and arg validation | Index-based agent query shifts after finished-agent erasure (unsafe across steps for polling adapters); no routes/signals/generators/builders/conflicts/kombi params; agent id not queryable | tests: C ABI (bad dt/handedness, overlap spawn, time, state, destroy-null) | Godot adapter can start but contract gaps block robust integration | Id-based query + builder access in M7 (prerequisite for adapter) |
| L1 | OTS XML network/scenario/run loading (CORE) | ots-xml (243 files; parsers Xml/Network/Demand/Definitions/Scenario/Run/Control/Model/Od/Animation; XSD ots.xsd family; ConflictBuilder at load) | absent (programmatic builders + C ABI straight lanes only) | **OMITTED** | Nothing | Network import in OTS-native format; scenario/run definitions | tests: ParserTest exact asserts in OTS; RDTE: none (absent) | Reusable-engine users cannot load networks except via code | Decide format at M5 (UNDECIDED D2): native JSON/YAML vs OTS-XML vs OpenDRIVE-first |
| L2 | OpenDRIVE import (GAME-RELEVANT) | ots-opendrive (151 files, 139 generated bindings; OpenDriveParser build() + buildConflicts(); ASAM OpenDRIVE 1.6 XSDs; LHT rule->KEEPLEFT inert) | absent | **OMITTED** | Nothing | City-data import from OpenDRIVE (lane geometry, roads, junctions, signals) | No test (absent); OTS OpenDriveParserTest is a Swing main, not JUnit | Red Dust real-world geography likely needs some GIS/road-data import; OpenDRIVE is candidate | M5 after conflict generalisation (C6); effort L/XL (D2) |
| L3 | GIS/animation data, Swing/web visualisation, editor (OUT-OF-SCOPE) | ots-animation(114)+ots-animation-data(43)+ots-swing(28)+ots-web(22)+ots-editor(125, 0 tests) | absent by design (core has no presentation; examples print text) | **NOT_APPLICABLE** | Agent world positions exposed for external rendering (agentWorldPosition, C ABI state) | Everything presentation/editorial | n/a | Correctly out of core; Godot is the presentation layer | Never port; M7 adapter consumes positions |
| L4 | Co-simulation (Sim0MQ transceiver) (OUT-OF-SCOPE) | ots-cosim (38 files, 0 test Java; AbstractOtsTransceiver, modes OTS/HYBRID/EXTERNAL, ScenarioTacticalPlanner) + ots-cosim-0mq (Sim0MQ PAIR socket) | include/rdte/c_api.h (native embedding contract instead of socket protocol) | **NOT_APPLICABLE** | In-process C ABI stepping/state contract (subset) | External-simulator protocol, hybrid control modes, dead reckoning | n/a (OTS module itself has 0 tests) | Socket co-sim not needed for embedded game use | Omit protocol; revisit only for research coupling (D4) |
| L5 | Demo/example models (OPTIONAL) | ots-demo (CircularRoad, Straight, ShortMerge, TurboRoundabout, FundamentalDiagram, TrafCod, Strategies... each with main Swing UI) | examples/scenario.cpp (LHT signalised junction, text output) | **NOT_APPLICABLE** | One headless scenario example | OTS demo catalogue (Swing-bound) | tests: scenario runs clean (exit 0, interventions 0) | Native example suffices; OTS demos are presentation-coupled | Add headless scenario examples per milestone, not ports |
| L6 | Programmatic network builders (RDTE-native) (GAME-RELEVANT) | No OTS equivalent builders (networks via LaneFactory in code or XML import; LaneFactory.makeLink hardcodes KEEPRIGHT) | include/rdte/builders.hpp + src/builders*.cpp (two-way roads/chains, 4-way junction, roundabout, pedestrian crossing) | **IMPLEMENTED** | Correct-by-construction networks in both handednesses with conflicts/lights | Builder scope narrow (axis-aligned 4-way, single-lane roundabout, no T/Y-junctions, no tapers/weaves, no lane drops) | tests: builders validate; multilane movements exact connector assertions; both-handedness geometry | Game world-building currently depends on these; city-scale building needs import (L1/L2) | Extend incrementally; import strategic (M5) |

> Reading note: `IMPLEMENTED` below means RDTE behaviour verified at
> formula level (rows D1/D2/D6) or, for RDTE-native rows (K3/K4/K5/L6),
> implemented and smoke/behaviourally tested. Every `PARTIAL` row names
> the exact missing semantics.

## 6. Semantic fidelity analysis *(partly verified — see subsections)*

### 6.1 IDM family — formulae verified line-by-line

OTS sources: `ots-road/.../tactical/following/{AbstractIdm,Idm,IdmPlus,IdmPlusMulti,AbstractCarFollowingModel}.java`.
RDTE: `include/rdte/car_following.hpp`.

- Free term `a·(1−(v/v0)^δ)` floored at `−b0`: RDTE `idmFreeTerm` matches,
  **except** RDTE special-cases `desiredSpeed ≤ 0` (stopped ⇒ 0, moving
  ⇒ `−b0`). In OTS, `v0=0, v>0` gives `pow(+∞,δ)=+∞` ⇒ floored `−b0`
  (same outcome); `v=0, v0=0` gives `0/0=NaN`, and the Java ternary
  `aFree > -b0 ? aFree : -b0` yields `−b0` for a **stopped** vehicle,
  whereas RDTE yields 0. RDTE's choice is the sensible limit and is
  deliberate, but it is *not* OTS-literal. No test pins either behaviour
  at `v0=0` (see §7).
- Dynamic headway `s* = max(s0, s_des + v'·Δv/(2√(a·b)))`,
  `v' = v` if `Δv<0` else `(1−κ)v + κΔv`: RDTE matches exactly
  (`dynamicHeadwayTerm`, `dynamicDesiredHeadway`).
- IDM interaction `−a(s*/s)²` added to free term; IDM+ `a(1−(s*/s)²)`
  taken as `min(free, interaction)`; IDM+multi with `i`-scaled desired
  headway, cumulative-length-subtracted effective distance, `nLeaders`
  default 2: RDTE matches exactly (`followingAccelerationEx`).
  Micro-difference: OTS multi checks `i > n` *after* processing a leader
  and breaks, i.e. it processes at most `n` leaders starting at `i=1`
  — same count as RDTE's `i < nLeaders` loop. OTS adds the leader's
  length to the cumulative sum only if `< n` remaining and length
  non-null; RDTE always adds (lengths are always present). Equivalent
  for RDTE's inputs.
- Non-positive first gap ⇒ `−∞`: OTS guards in
  `AbstractCarFollowingModel.followingAcceleration`; RDTE guards in
  `followingAccelerationEx`. Match. RDTE additionally returns `−∞`
  mid-chain in IDM+multi when an effective distance is ≤ 0; OTS would
  divide by it (producing `±∞`/NaN propagation through `min`). RDTE's
  guard is safer and behaviourally aligned after vehicle bounding.
- Desired speed: **documented deviation, verified.** OTS
  `IdmDesiredSpeedModel.desiredSpeed` returns `min(maxVehicleSpeed,
  fSpeed·130km/h)` whenever a GTU-type limit is present (the `else if
  (speed != null)` early-return is skipped), i.e. it *ignores both* the
  lane and type limits in that case, despite its own Javadoc claiming
  min-of-limits. RDTE implements min-of-all-applicable-limits. This is
  an intentional correction of an OTS defect; it must be called out
  wherever "OTS defaults" are claimed. RDTE test
  `testCarFollowing` pins RDTE semantics (130 no-limit; enforced cap
  60; soft 78) but does **not** test the both-limits-present case
  against either behaviour.

### 6.2 Relaxation — Dynamic verified; Lmrs/Static initialisation differs

OTS: `.../tactical/util/lmrs/Relaxation.java`. RDTE:
`car_following.hpp` (`requiredRelaxationLevel`, `interpolatedHeadway`)
+ relaxation block in `src/simulation.cpp`.

- `requiredRelaxationLevel` formula (incl. `s<s0 ⇒ +∞`, degenerate
  `possible≤0` branch): RDTE is a faithful transcription. ✔
- Dynamic init on new leader: OTS `k = max(kCur, min(kReq,1))`,
  claimed `T=(1−k)·Tmax`, claimed `κ=k`. RDTE: same, with `kCur =
  rel.kappa`. ✔ (RDTE's `followingAcceleration` then uses
  `rel.T`/`rel.kappa` only when `relaxation==Dynamic` for κ — match.)
- Dynamic relax step: OTS decays claimed κ by `(1−dt/tau)` and moves
  claimed T toward Tmax with ratio `min(dt/tau,1)`. RDTE does the same
  both with a same leader and leader-free. ✔ Note RDTE uses the
  simulation `dt` where OTS uses the `DT` *parameter*; if a user sets
  `DriverParams.dt ≠ SimulationConfig.dt` the two diverge (RDTE's
  `DriverParams::dt` is documented "informational" and otherwise
  unused — a latent trap, see §9).
- HeadwayRelaxation (LMRS/STATIC) init: OTS initialises claimed T from
  the **leader's lane-change desire** (`NEW_LEADER` trigger →
  `leader.DLC`) or ego's desire (`EGO_LANE_CHANGE`). RDTE always
  initialises from desire 0 ⇒ `T=Tmax` for both kinds, and never
  implements the ego-lane-change trigger. **Deviation** (acknowledged
  in RDTE code comment), affects Lmrs/Static following after every
  leader change.
- Relax *timing*: OTS calls `relax()` only when no lane change was
  initiated that step (`LmrsUtil.determinePlan`), and also initialises
  relaxation on ego lane change. RDTE relaxes on every deciding step
  (before the lane-change decision) and never on ego lane change.
  Kernel equations match; trajectories after lane changes diverge.
- `HeadwayRelaxation.isSafeGap` in OTS throws
  `UnsupportedOperationException`; RDTE's free `isSafeGap` silently
  applies the Dynamic formula under any relaxation kind. The
  simulation only calls it under Dynamic+Relaxed (correct), but the
  public API contract differs from OTS. Minor.

### 6.3 Gap acceptance

OTS: `.../util/lmrs/GapAcceptance.java` — **three** kinds: INFORMED,
EGO_HEADWAY (INFORMED + follower TMAX temporarily overridden with
ego's TMAX), RELAXED (factory default in current `LmrsFactory`).
RDTE: `src/simulation.cpp` lane-change initiation block (Relaxed and
Informed only; EGO_HEADWAY omitted).

- RELAXED: OTS checks target-leader gap (ego as follower) and
  target-follower gap (follower following ego) with
  `isSafeGap(…, k=desire)`, **plus** a third check: leaders in the
  *second* adjacent lane changing into the target lane must be safe
  following ego (`acceptLaneChangers…` in INFORMED; explicit
  second-lane loop in RELAXED). RDTE implements the first two checks
  and the alongside veto, but **not** the second-lane-changer check
  (neighbours are only ever the immediate lane). **PARTIAL.**
- INFORMED: OTS threshold `−b·desire`; ego sync-acceleration to target
  leader ≥ threshold, follower sync-acceleration to ego ≥ threshold,
  plus second-lane-changers. RDTE implements ego+follower with
  `synchronizationAcceleration`, threshold `−b·desire`. Partial for
  the same missing third check.
- OTS INFORMED/RELAXED are *model-chosen pairings* (relaxation kind
  constrains admissible gap model: HeadwayRelaxation cannot do
  RELAXED). RDTE enforces "Relaxed only under Dynamic, else Informed"
  inside the simulation but exposes both kinds in config without
  validation. Minor API difference.

### 6.4 Lane-change incentives (LMRS)

OTS: `.../tactical/lmrs/*Incentive*.java` (18 incentive classes) +
`.../util/lmrs/{Desire,Urgency,Synchronization,Cooperation,Tailgating}.java`.
RDTE: desire computation in `src/simulation.cpp` (route / speed /
stay-on-slow-lane only).

- **Route**: OTS `IncentiveRoute.getDesireToLeave(x0,t0,x,n,v) =
  max(1−x/(n·x0), 1−(x/v)/(n·t0))` clamped ≥0, with `n` = number of
  lane changes required and `x` = distance to the last legal change
  point from lane-structure info, plus cross-lane desire arbitration
  (a side desire smaller than current becomes the current desire;
  larger becomes a *negative* blocking desire). RDTE uses `n=1`,
  distance to lane end, route-next-lane detection, no arbitration, no
  negative desires. Formula kernel matches; semantics are a
  **simplification** (multi-lane mandatory moves rely on repeated
  single steps + routing, untested for 3+ lane mandatory sequences).
- **Speed**: OTS `IncentiveSpeedWithCourtesy` computes perceived
  speeds `vCur`/`vTarget` (falling back to desired speed when no
  leader), `aGain=(a−aCur)/a` if `aCur>0` else 1 (unclamped), and the
  congestion asymmetry on the **right** side only
  (`min(dv,0)` when `vCur ≥ vCong`). RDTE gates the incentive on
  being impeded (`leader.speed < desired−0.5`) — OTS has no such
  gate, so RDTE will not change toward a faster adjacent lane when
  unimpeded (e.g. higher-limit lane) where OTS would. RDTE clamps
  `aGain` to [0,1] (OTS does not) and generalises the congestion
  asymmetry to the slow side (correct handedness adaptation,
  deliberate). **Behaviourally similar, not equivalent.**
- **Stay-on-slow-lane**: OTS `IncentiveStayOnSlowLanes` finds the
  route-urgency-defined slowest lane and returns `−1` (block) toward
  the fast side and `dFree`/`dSync` (congestion-dependent) toward the
  slow side. RDTE returns a constant 0.7 toward the slow side when
  not overtaking and the slow lane is not much slower. Intent matches;
  **mechanism and values differ**. No test compares the resulting
  desire values against OTS.
- **Missing entirely**: queue, bus-stop, courtesy (incentive),
  get-in-lane, keep, socio-speed (+ `SocioDesiredSpeed`), route-
  courtesy and plain speed incentives; the Desire/Urgency split
  (urgency drives cooperation strength and cancellation); tailgating.
  RDTE has no `urgency` state at all.
- **Initiation/cancellation**: OTS LMRS initiates at desire/sync
  thresholds (`dFree/dSync/dCoop` per Synchronization state machine)
  inside `LmrsUtil.determinePlan`. RDTE initiates when
  `desire ≥ dFree` and cancels (pre-edge only) when a vehicle is
  alongside. `dSync` is used nowhere in RDTE lane-change decisions;
  `dCoop` gates courtesy. **PARTIAL.**
- **Aggregation (major simplification)**: OTS combines mandatory
  incentives by max-|desire| per side, voluntary by **sum**, scales
  voluntary by `thetaV` (suppressed when mandatory desire is large and
  opposing signs), applies `lambda_v`, and derives **urgency** =
  mandatory clamped to `[0, desire]`. Urgency drives cooperation
  strength, sync decel bounds and indicator state. RDTE takes a
  per-side max of three desires and has no urgency at all — so
  (a) several weak voluntary desires cannot trigger a lane change,
  (b) negative (blocking) desires do not exist, and (c) every
  urgency-gated OTS behaviour is approximated. This, with perception
  (G1), is the largest tactical fidelity gap.
- OTS initiation also has *continuation leniency* (considered desire
  = 1.0 if already changing in that direction) and five extra
  rejection checks in `acceptLaneChange` (legal-possibility,
  conflict/light decel < −bCrit, parallel merge vehicle < 10 m,
  partial overlap, second-lane cut-in follow accel < −B). None are
  in RDTE. OTS has no explicit cancellation: a later step with
  desire < dFree simply plans `direction=NONE` and recomputes the
  path (curving back under EDGE). RDTE's explicit pre-edge alongside
  cancel is a different mechanism.

### 6.5 Synchronisation & courtesy

- OTS `LmrsUtil.synchronizationAcceleration` = follow-single-leader
  with `setRelaxation(desire)` applied (κ untouched for Dynamic,
  i.e. claimed κ remains — *not* forced to 0). RDTE
  `synchronizationAcceleration` forces `κ=0` under Dynamic. Wait:
  RDTE passes `kappa=0.0` with comment "kappa excluded (0) for
  Dynamic". In OTS, `setRelaxation` for DYNAMIC only overrides T;
  κ stays at its claimed value. ** Deviation found by this audit**
  (RDTE doc comment in MODELS.md says "κ=0, as in OTS LmrsUtil" —
  that claim is incorrect for the Dynamic case; it is correct only
  in the sense that HeadwayRelaxation has no κ). Impact: sync
  accelerations during gap acceptance/courtesy with a relaxed κ
  differ from OTS.
- OTS Cooperation.PASSIVE: follower follows the lane changer with
  `followSingleLeader`, floored at `−urgency·(b if urgency≥dCoop
  else b0)`, for changers with desire ≥ dCoop. RDTE courtesy: only
  for snapshot changers targeting ego's lane with desire ≥ dCoop,
  uses sync acceleration to the changer's rear gap, no urgency
  floor, no `b0` cap. **PARTIAL/different.**
- OTS also has Cooperation.NONE / PASSIVE_MOVING (creep-speed gate,
  9 km/h) and Synchronization variants PASSIVE / PASSIVE_MOVING /
  ALIGN_GAP / ALIGN_GAP_MOVING (the last is the factory default),
  with merge-distance logic, gap-middle alignment and the
  `−urgency·bUrg` decel bound. RDTE has none of these states.
  **PARTIAL/OMITTED** (matrix E5/E6).

### 6.6 Perception & leader search

OTS: `.../gtu/perception/**` (categories: Leader/Follower/Neighbors/
Infrastructure/Traffic…; mental models AR/SDM/channel; lane-structure
reachability over the branching `LaneStructure` LaneRecord graph with
`Reachability.REACHABLE` (single root record; used for car-following
leaders) vs `ALL_BRANCHES` (all root records at splits/merges; used by
sync/coop/courtesy); lookahead 295 m / lookback 200 m defaults).
Mental/estimation/anticipation layers (Fuller/Sum/AR/Channel, SDM,
FactorEstimation, CONSTANT_SPEED) have no RDTE counterpart; note the
OTS *default* wiring (`LmrsFactory`) is Estimation.NONE /
Anticipation.NONE / Fuller NONE, so RDTE's direct snapshot matches
OTS's default perception mode, not its optional human-factors modes.
RDTE: single navigation path (route successor or
straightest successor chain) + mapped positions in the immediate
neighbour lane (`leaderChain`, `followerInLane`, `alongsideInLane`).

Consequences (all verified in `simulation.cpp`):

- Leaders on *diverging branches* off the chosen path are invisible;
  at a fork the agent sees only its own branch. OTS perceives across
  branches within lookahead.
- While lane-changing, RDTE follows leaders in origin + target lane
  only; OTS additionally considers second-lane changers (see §6.3).
- Neighbour-lane positions are mapped by relative arc length
  (`mappedS` = `s/lenFrom·lenTo`), which distorts gaps when parallel
  lanes have different lengths (e.g. tapers, connectors). OTS uses
  actual lane-structure positions.
- Perception is capped per fidelity level in RDTE; OTS perception
  distance comes from lane-structure lookahead/lookback parameters
  (295 m / 200 m defaults do match RDTE `DriverParams`).
- Mental perception (anticipation/reactiveness channels, AR/SDM
  driving-task models): **OMITTED**, replaced by direct snapshot
  state. This is a deliberate native simplification but removes
  OTS's perception-error/anticipation semantics entirely.

### 6.7 Vehicle dynamics & integration

- OTS operational movement is ballistic per segment
  (`SegmentsSingle`: `v·dt + ½a·dt²`), with plan segments split at
  events (lane edges, lane-change edges) and tactical re-planning at
  the model `DT` (default 0.5 s) via DSOL event scheduling; agents
  are *not* synchronised to a global step and can decide at
  staggered times. RDTE: global fixed-step, snapshot decisions,
  ballistic integration with mid-step zero-clamp
  (`travel = v²/(2|a|)` when speed would cross zero — consistent
  limit). **Scheduling REPLACED** (documented in ARCHITECTURE.md);
  trajectory-level equivalence to OTS is therefore not expected even
  with identical accelerations, because decision times differ.
- Acceleration bounding — **correction to RDTE docs**: OTS
  `VehicleModel.MINMAX.boundAcceleration` exists (bounds by GTU
  max-acceleration / max-deceleration), but a repo-wide grep in this
  audit verifies it has **no call site** in ots-core/ots-road
  tactical/operational code (only `getTurnRadius` and
  `isBrakingLightsOn` are consumed). In the default LMRS flow the
  effective bound is only `SimpleOperationalPlan`'s
  `a ≥ −100 m/s²` clamp (plus the −inf guard). RDTE *always* bounds
  to per-preset `[minAcceleration, maxAcceleration]`. That is a
  deliberate, safer game-engine choice — but trajectories under hard
  braking will differ from OTS, and claims of the form "bounded as
  in OTS VehicleModel.MINMAX" must be qualified (fixed in MODELS.md
  by this audit). OTS `VehicleModel.NONE`/mass-based variants are
  omitted in RDTE (no unbounded mode).
- Braking lights: RDTE `brakingLightsOn` reproduces the OTS rule
  (threshold speed constant differs in the 5th decimal: RDTE
  6.9444444 vs OTS 6.944) but is **dead code** — nothing in the
  simulation sets/reports braking-light state. OTS exposes it via
  GTU events/banner. Status: implemented-but-unwired (PARTIAL).
- Turn radius / lateral dynamics / mass & inertia: OTS
  `VehicleModel.getTurnRadius` (default `2·length`), mass-based
  model. RDTE: no lateral dynamics; lane-change lateral motion is a
  `smoothstep` interpolation used only for `agentWorldPosition`.
  **OMITTED/REPLACED.**

### 6.8 Conflicts, junctions, signals, roundabouts, crossings

- Priority assignment: RDTE `defaultConflictPriorities` verified
  against OTS `DefaultConflictRule.getConflictRules` branch-by-branch:
  all-stop, equal/yield-stop pairs, priority-vs-yieldlike — **match**
  in RHT, with RDTE mirroring the direction test for LHT (OTS is
  RHT-only; its comment says "Based on right- or left-hand traffic"
  but the `diff>0 ⇒ 2 from right` logic hard-codes priority-to-the-
  right). Differences: (a) OTS *throws* on BusStop-BusStop and on
  unhandled priority combinations; RDTE silently falls through to
  `Yield/Yield` (e.g. BusStop vs Yield). (b) Angle normalisation
  boundary: OTS loop yields `[-π,π]`, RDTE `(-π,π]`; at exactly
  `−π` the two rules assign opposite priority. Measure-zero but a
  real semantic difference. (c) OTS has no `Split` handling in this
  rule (separate `SplitConflictRule`); RDTE embeds Split in the same
  enum and skips yielding for it. ✔/PARTIAL.
- Conflict *semantics* (when to yield/stop, all-stop ordering,
  commitment, deadlock break) are RDTE-invented (`simulation.cpp`
  §conflicts): OTS conflict handling lives in tactical
  `AccelerationConflicts` + `ConflictUtil` with priority-based
  stopping at estimated conflict arrival, plus `ChangeLane`/
  blocking GTU mechanics. RDTE behaviour is plausible and tested by
  completion/no-overlap, but it is **not** OTS-equivalent and has no
  quantitative reference (see §7). The 150 m gating, 30–80 m approach
  window, clearance formula (`0.5 + w_ego/2 + w_other/2`), feeder-lane
  detection and committed-vehicle rule are all RDTE heuristics with
  no OTS counterpart parameters.
- Traffic lights: OTS model is a full cycle controller ecosystem
  (`TrafficLight`, cycle controllers, detectors, `TrafficLightUtil`
  dilemma-zone logic, turn-on-red via `allowTurnOnRed`-equivalent
  infrastructure, pre-green/black handling in tactical plans). RDTE:
  pure time-function programs + manual override; red ⇒ IDM-stop;
  yellow ⇒ stop iff `0.5v²/(dist−s0) ≤ bCrit` (RDTE's dilemma rule,
  simpler than OTS `TrafficLightUtil`); green/black ⇒ nothing;
  turn-on-red only when the *navigation successor heading change*
  exceeds 0.5 rad (RDTE heuristic). **PARTIAL.**
- Roundabouts: OTS has no dedicated roundabout builder semantics;
  roundabouts are ordinary lane/conflict networks (entry merges via
  conflicts). RDTE's builder is a native construction with the same
  conflict-based entry discipline. Circulation direction by
  handedness is RDTE-correct for LHT (OTS networks are built RHT).
  Priority assignment for exit-vs-circulating geometric crossings in
  RDTE (`builders_roundabout.cpp`: exit yields to circulating arc)
  is a builder choice with no OTS reference. **PARTIAL (native).**
- Merges/diverges: RDTE split conflicts are no-ops; merge priority
  in the four-way builder gives straight movements priority (native
  rule, not OTS DefaultConflictRule). Highway merge test passes by
  completion. **PARTIAL.**
- Pedestrian crossings: RDTE registers one conflict pair
  (vehicle Yield/Stop, pedestrian Priority). OTS crossings are
  conflict objects among lane-based objects with pedestrian GTU
  tactical behaviour (walking model, yielding rules in
  `AccelerationConflicts`/pedestrian planners). RDTE pedestrians use
  the vehicle IDM machinery on footpath lanes. **PARTIAL.**

### 6.9 Public transport, stops, pedestrians, bicycles

- PT: OTS has `tactical/pt/BusSchedule` (route with per-stop
  departure/dwell/forceSchedule), `AccelerationBusStop`
  (STOP_DISTANCE = 15 m, speed == 0) + `IncentiveBusStop`, a
  `BusStopPerception` category, a `BusStop` lane object, and a
  separate `BusStopConflictRule` (bus priority iff LEFT indicator;
  exactly-one-BUS_STOP-link selection in `ConflictBuilder`).
  **Important:** neither bus-stop incentive is wired in the default
  `LmrsFactory.create` — scheduled PT requires custom planner
  wiring in OTS too. RDTE: `StopArea` dwell for allowed classes,
  once per agent per stop, blocking the lane; no departure priority,
  schedules, lines or passenger exchange. **PARTIAL** (acknowledged
  in ARCHITECTURE.md), arguably closer to *custom-wired* OTS PT than
  to default OTS LMRS.
- Pedestrians: **OTS has no pedestrian model to port** — grep
  verifies `PEDESTRIAN` exists only as a `GtuType` with *no template
  in DefaultsNl* (it would resolve to no characteristics), no
  tactical planner, no crossing class/logic; pedestrians can only be
  generic `LaneBasedGtu`s. RDTE pedestrians (IDM-on-a-lane with
  RDTE-invented 0.5×0.5 m @ 6 km/h preset, no lane changes, single
  registered crossing conflict) are therefore comparable in spirit;
  the gap is realism (free-space walking, kerb/gap behaviour), not
  OTS parity. **PARTIAL** (matrix I2). Earlier RDTE doc wording
  implying DefaultsNl-sourced pedestrian dimensions was wrong and
  has been corrected.
- Bicycles: OTS likewise has no bicycle-specific behaviour (no
  abreast/overtaking logic, grep-verified); `MOPED` type exists
  inheriting BICYCLE. RDTE matches the generic approach
  (`mayChangeLane=false`, slow-side confinement) but has no moped
  class. **PARTIAL** (I3).
- ACC/CACC (`road/gtu/control`: Linear/Ploeg ACC/CACC, DelayedActuation)
  is a separate longitudinal-control family that can substitute the
  tactical planner — entirely absent in RDTE. OPTIONAL (B6).

### 6.10 Demand, generation, routing, assignment

- Generators: OTS `LaneBasedGtuGenerator` schedules via DSOL events,
  queues when room is insufficient (`CfRoomChecker`,
  `CfBaRoomChecker`, `TtcRoomChecker`), and supports headway
  generators `CONSTANT/EXPONENTIAL/UNIFORM/TRIANGULAR/TRI_EXP/
  LOGNORMAL` over time-varying `DemandPattern`/`Arrivals` (no class
  literally named "Poisson"; arrivals integrate demand over slices).
  RDTE: exponential headway only (matching OTS `HeadwayGenerator`
  `-ln(U)/demand`), fixed preset characteristics, entry-gap =
  stopping distance `v²/(2b)+s0` at spawn speed (stricter than OTS
  Cf checkers in the tested sense), retry next step. **PARTIAL.**
- OD: OTS `OdMatrix` (origin×destination `Node`×`Category`×
  `DemandPattern`), `OdApplier` creates generators proportional to
  demand, `SplitFraction` per-node destination fractions over time;
  characteristics drawn by `DefaultLaneBasedGtuCharacteristicsGeneratorOd`.
  RDTE: nothing. **OMITTED** (J4/J5).
- Routing: OTS routes are node lists; shortest path via JGraphT
  Dijkstra or A* over links by `LinkWeight` (LENGTH default;
  LENGTH_NO_CONNECTORS with 1e6 connector penalty for via-routes);
  `DefaultRouteGenerator` caches and weighted-draws connectors;
  `ProbabilisticRouteGenerator` draws from frequency distributions.
  RDTE: single lane-graph Dijkstra (length + 25 m lane-change
  penalty — RDTE-invented cost) computed externally by callers,
  followed statically; optional `autoReplan` re-runs it at lane ends
  when off-route. **PARTIAL.** (No `NetworkRouteChoice` class exists
  in OTS despite the name being commonly assumed.)
- Distributions for vehicle characteristics (e.g. OTS truck max-speed
  Normal(90, 2.5) via `ContinuousDistSpeed`): RDTE presets are
  constants. **OMITTED** (A3/J3). OTS `LmrsFactory` additionally
  draws `fSpeed/fSpeedGtu` (and optionally vGain/socio) from
  truncated-normal/lognormal/triangular streams when a stream is
  set — RDTE constants only (A2).

### 6.11 Scheduling, determinism, statistics, detectors

- Scheduling: DSOL DEVS event simulator with replications/warm-up
  (`REPLACED` by fixed-step; see §6.7). There is **no fixed simulator
  step in OTS**: `Gtu.move()` schedules the next move at plan end;
  the familiar 0.5 s is the per-GTU tactical `DT` *parameter*
  (used for plan duration and relaxation), not a DSOL step. An
  optional `alignStep` grid exists with no caller found in main
  sources (UNVERIFIED). RDTE has no replication, warm-up, or event
  queue; `runUntil` steps at fixed `dt`.
- Determinism: RDTE claims same-seed bit-identical trajectories and
  tests generator determinism (agent count + trajectory comparison
  in `testGeneratorsAndDeterminism`). Caveat: determinism is *not*
  order-independent in general — decisions read mutable
  `agent.conflictWaits`/relaxation state updated during the decision
  loop, and agents vector order affects all-stop tie-breaks only via
  id (stable), but generator spawning appends agents mid-run by
  design. The tested claim (two identical runs identical) holds;
  "independent of agent iteration order" (ARCHITECTURE.md) is only
  true for the snapshot-read inputs, not for the in-loop state
  writes (§9 risk).
- Statistics/detectors: OTS has KPI sampling (`ots-kpi`: sampled
  data, indicators — speeds, flows, travel times…) over GTU/link
  trajectories. RDTE: `SimulationStats` counters (spawned/finished/
  lane changes/safety interventions/blocked) + lane detectors
  (front-crossing counts with class filter). State-aggregation
  indicators, time series, OD/travel-time measurement: **OMITTED**.
  Detectors also miss OTS detector semantics (occupancy, lane-change
  detectors, double detectors).

## 7. Test and evidence audit

### 7.1 RDTE test suite structure

Single binary (`tests/test_main.cpp`, 39 sections, 271 executed
assertions, 213 macro sites). Harness: global pass/fail counters,
`CHECK` prints `FAIL file:line msg`; exit code reflects failures
(verified: suite reports `271 passed, 0 failed`). One CTest test
contains the whole suite — a failure anywhere fails the single entry.

### 7.2 Test quality by family

| Family | Evidence type | Assessment |
|---|---|---|
| Units/geometry | Analytic exact values (36 km/h, polyline length 7, intersection t=u=0.5, angle wrap) | **Quantitative.** No edge cases: empty/single-point polyline, zero-length segments, `normalizedAngle` at ±π boundary (the §6.8 discrepancy is untested). |
| IDM/IDM+ analytic | Exact equilibrium/free-term/headway values; `−∞` on non-positive gap; desired-speed cases; κ reduces s* | **Quantitative — the strongest tests in the suite.** Gaps: no both-limits-present desired-speed case; no `v0=0` case; IDM+multi only inequality (`aM ≤ aSingle`), no exact value; no parameter-validation failures beyond `b0<b`; approachTargetSpeed only sign checks. |
| Relaxation/gap | Exact `k_req` at equilibrium (0), `s<s0 ⇒ ∞`, standstill; safe/unsafe booleans | **Quantitative for the formula.** No test of relaxation *dynamics* (κ/T evolution over time, leader-change re-init, Lmrs/Static init — the §6.2 deviation is untested). |
| Presets | Constant dimensions/max-speeds | Smoke-exact. Pedestrian values asserted are RDTE's own (no OTS source exists — §6/§8); truck Normal-distribution nature untested (absent). |
| Handedness builders | Offset signs, slow-lane identification, validate() empty, priority-to-side both handednesses, all-stop pair | Quantitative for construction. No test that geometry is *not* mirrored in absolute coordinates beyond offset signs. |
| Signals (program) | Colour at phase boundaries, offset program | Quantitative for `SignalProgram`. No yellow-dilemma boundary test (required decel vs bCrit equality), no turn-on-red heading-threshold edge. |
| Integration (most sections) | Completion (agent finished), no-overlap (min gap > threshold), safetyInterventions==0, coarse speed/gap bands | **Behavioural/self-consistency.** These prove absence of deadlock/overlap in the tested scenarios, not model correctness: e.g. platoon settles "near leader speed ±2 m/s", gap bands 20–35 m. A wrong-but-stable model (wrong κ, wrong desire) would pass most of these. |
| Lane-change overtake (RHT+LHT) | Saw changing, direction == overtaking side, entered fast lane, overtook, no interventions | Behavioural. No quantitative desire/gap-acceptance assertions; cancellation path untested. |
| Junctions/roundabouts/merge/crossing/stress | Completion + no overlaps + ordering (EW before NS, NS after EW, mainline speed > 8) | Behavioural/regression (several are genuine deadlock regressions — valuable). No throughput/yield-timing reference values vs OTS. |
| Pedestrian/bicycle classes | Non-overlap on footpath; car rejected from footpath | Smoke. No crossing-interaction quantity (vehicle stop position/delay). |
| Fidelity | Far agent is `Low`, still follows, no interventions | Smoke. No test that Medium/Low actually skip decisions (nextDecisionStep) or cap perception; stale-acceleration behaviour untested. |
| Generators/determinism | Spawn count band 20–70 in 180 s; two seeded runs identical trajectories | Count band is loose (Poisson-compatible). Determinism comparison is exact-equality over recorded state — good — but only for the generator scenario shape tested. |
| Routing | Route endpoints, directedness (no reverse route), trivial route | Smoke-quantitative. No cost-optimality assertion (chosen route vs alternative costs), no lane-change-penalty effect test, no unreachable-with-class-filter test. |
| Bus stop | Dwell ≥ 6 s near stop, served flag, departs, car waits, car unaffected at bus-only stop | Behavioural, adequate for the implemented semantics. |
| Config variants | For each of 5 variants: no overlap, no interventions, settles near leader speed | Smoke across variants. Would pass even if Lmrs/Static relaxation were broken (init-to-Tmax still follows safely). |
| Per-class speed limit | Truck < 68 km/h (limit 60 vs general 100) | Quantitative-ish (band). |
| Detectors | Exact counts incl. class-filtered | Quantitative for implemented semantics. |
| C ABI | Null/bad-arg rejection, create LHT, lane, spawn, overlap rejection, time, agent state, destroy-null | Contract smoke. No neighbour/successor wiring effect tested (they are exposed but unused in the test), no multi-agent stepping trajectory check. |

### 7.3 OTS's own test landscape (symmetry check)

OTS test-file counts (`src/test`, incl. helpers): ots-core 43 files /
59 `@Test`, ots-road 28/47, ots-base 23/61, ots-trafficcontrol 3/7,
ots-kpi 11/9 (indicator tests are largely `assertNotNull(toString())`
smoke), ots-xml 9/11 (parser exact-value asserts, e.g. link length
281.2±1e-3), ots-opendrive 1 file with **0** `@Test` (a Swing `main`),
ots-web/ots-cosim/ots-editor **0** tests. Key facts for this audit:

- There is **no `IdmTest`** in OTS. Closest are `CarTest` (construction/
  storage asserts only), `LaneBasedGtuTest`, `HeadwayGtuTest`,
  `LmrsFactoryTest`, `LaneChangeInfoTest`, `ConflictTest`, `LaneTest`.
  RDTE's analytic IDM tests are therefore *stronger* than OTS's own
  following-model coverage — a point in RDTE's favour that cuts against
  any "tests pass, therefore equivalent" inference in both directions.
- **No golden/reference-output files exist** in either codebase: OTS
  tests use exact expected values with tolerances (1e-4…0.1) for
  geometry/parameters and invariants for behaviour; scenario XML
  resources are inputs, not expected outputs. Cross-validation of
  RDTE against OTS trajectories would require *creating* reference
  runs (OTS would need to be built and run — out of scope for this
  documentation ticket, recorded as roadmap M1/M6 evidence work).
- Surefire excludes `**/IT*.java` (no such files exist).

### 7.4 Cross-checks against OTS reference outputs

**None.** No RDTE test runs an OTS scenario, compares trajectories or
statistics against OTS output, or uses published OTS test expectations.
All expected values are either analytic (IDM core) or self-consistency
bands. The suite therefore establishes *internal* correctness of the
tested formulas and *robustness* (no deadlock/overlap) of the tested
scenarios — it does not establish OTS equivalence anywhere. Several
integration tests explicitly encode RDTE-invented heuristics
(commitment, deadlock-break) as regressions, which is correct
engineering but further from OTS semantics.

### 7.5 Benchmarks

`benchmarks/bench.cpp`: highway (N cars pre-spawned on one lane,
`agent-steps/s` over wall time) and junction (generators). It measures
throughput of the current implementation on the current machine —
valid as a *performance regression* signal, **not** as simulation
validity evidence (fidelity-1, no correctness assertions in the
benchmark; spawned/finished reported but unchecked). `docs/PERFORMANCE.md`
quotes ~2.0M agent-steps/s (2026-12-29 container, GCC 15,
RelWithDebInfo) and design claims (binary-search occupancy, reused
scratch). This audit smoke-ran `rdte_bench 200 500` (≈3.95M/s — not
comparable to the documented configurations; counts differ by design).
No profiling (perf/VTune) evidence exists in-repo; "no per-step
allocations in hot loop" is only partially true (safety-clamp
occupancy vectors and leader buffers allocate per step — §9).

## 8. Dependency and replacement map *(verified from poms; narrative pending)*

OTS 1.8.1 (Java 17). Root-pinned versions: DJUNITS 5.4.1, DJUTILS 2.4.2,
DSOL 4.3.2, Sim0MQ 2.2.0, JFreeChart 1.5.6, JGraphT 1.5.2,
jakarta.annotation 3.0.0, JAXB 4.0.5, treetable 0.0.2, Jetty 12.1.2;
test: JUnit 6.0.0, Mockito 5.20.0.

Internal module graph (direct `org.opentrafficsim` deps per module pom,
verified by parsing all module poms in this audit):

- `ots-base` ← djunits, djutils-data, dsol-animation (no OTS deps)
- `ots-core` ← ots-base, dsol-core, jgrapht-core
- `ots-kpi` ← ots-base
- `ots-road` ← ots-core, ots-kpi
- `ots-trafficcontrol` ← ots-road
- `ots-animation` ← ots-kpi, dsol-animation-gis, jfreechart
- `ots-animation-data` ← ots-animation, ots-road
- `ots-opendrive` ← ots-road, jakarta/jaxb (ots-swing test-only)
- `ots-swing` ← ots-animation-data, dsol-swing, dsol-animation-gis, djutils-swing
- `ots-xml` ← ots-animation-data, ots-trafficcontrol, djutils-eval, jakarta/jaxb
- `ots-editor` ← ots-xml, ots-swing, treetable
- `ots-demo` ← ots-xml, ots-swing
- `ots-web` ← ots-xml, ots-animation-data, dsol-swing, jetty-ee10-servlet
- `ots-cosim` ← ots-opendrive, ots-swing, ots-xml (ots-road only transitively!)
- `ots-cosim-0mq` ← ots-cosim, sim0mq

RDTE replacement posture (zero third-party runtime deps, kept by this
ticket): DSOL → fixed-step snapshot simulation; DJUNITS → SI value
types; DJUTILS (eval/data/swing) → not replaced, excluded; JGraphT →
hand-rolled Dijkstra (`routing.hpp`); Sim0MQ/co-simulation → excluded;
JAXB/XML → excluded (no network import yet — see roadmap); JFreeChart/
Jetty/GIS animation → excluded (presentation).

Subsystem view of the same map (what each OTS dependency buys, and
RDTE's disposition):

| External lib (pinned) | Used by OTS for | RDTE disposition |
|---|---|---|
| DJUNITS 5.4.1 | Strong units everywhere | **Reimplemented** as SI value types (A1) |
| DJUTILS 2.4.2 (data/eval/swing/test) | Collections, expression eval (XML), Swing helpers, test harness | Excluded; test harness is RDTE's own macro counter |
| DSOL 4.3.2 (core/animation/swing/naming/introspection) | DEVS kernel, replications, events, animation | **Replaced** by fixed-step kernel (A5); animation excluded |
| jstats (via DSOL) | Non-uniform random distributions behind the 63 `*Dist*` wrappers | Omitted except exponential (A3) |
| JGraphT 1.5.2 | Shortest-path/A* over links | Replaced by lane Dijkstra (C4) |
| Sim0MQ 2.2.0 | Co-simulation wire protocol | Excluded; C ABI is the embedding contract (L4) |
| JAXB 4.0.5 + jakarta 4.0.2 | OTS-XML and OpenDRIVE bindings | Excluded for now; import format UNDECIDED (D2) |
| JFreeChart 1.5.6 | Swing graphs (fundamental diagram, contours) | Excluded (presentation) |
| Jetty 12.1.2 | Web animation server | Excluded (presentation) |
| treetable 0.0.2 | Editor tree widget | Excluded (editor out of scope) |
| JUnit 6.0.0 / Mockito 5.20.0 | OTS tests | RDTE uses dependency-free harness (deliberate; single-binary suite) |

Anomalies noted during pom inspection (UNVERIFIED, no build impact
assessed): root `dependencyManagement` references an undefined
`${jama.version}` property; `ots-cosim` imports picocli without a
direct pom dependency; `ots-animation` declares only `ots-kpi`
internally yet references core/road types (transitive resolution
unverified). None of these affect RDTE (it builds none of OTS).

## 9. Risks, defects and unresolved questions *(partly verified)*

Verified-in-source issues (severity is this audit's judgement):

1. **Synchronisation κ deviation** (§6.5): RDTE forces κ=0 where OTS
   keeps claimed κ. Affects informed gap acceptance and courtesy
   sync accelerations under Dynamic relaxation. Docs claim OTS
   equivalence — incorrect. *Correctness gap.*
2. **Desired-speed both-limits case untested** (§6.1): RDTE's
   intentional OTS-defect fix has no test pinning the both-limits or
   GTU-only cases. *Evidence gap.*
3. **Lmrs/Static relaxation init** (§6.2): desire-0 initialisation
   vs OTS leader-desire initialisation; variant-integration test
   (§7.2) cannot detect it. *Semantic gap for non-default configs.*
4. **Decision-loop state mutation** (§6.11): relaxation/conflict-wait
   writes happen during the per-agent decision loop while later
   agents read other agents' mutable wait state (all-stop ordering).
   Snapshot purity claimed in ARCHITECTURE.md is therefore
   approximate; results remain deterministic (fixed iteration order)
   but not order-independent as claimed. *Documentation/contract risk.*
5. **`DriverParams::dt` unused trap**: relaxation uses
   `SimulationConfig::dt`; a user setting the per-agent `dt` (named
   after OTS's model-step parameter) gets no effect and no warning.
   *API footgun.*
6. **Dead code**: `brakingLightsOn` (§6.7); `Lane::pointAt` ignores
   its heading out-param; `routing.hpp` has unreachable `(void)cls`
   after the return (cls *is* used in `relax` — the cast is dead
   code after `return`). *Hygiene only.*
7. **Per-step allocations** contradict PERFORMANCE.md's "no per-step
   allocations in hot loop": safety clamp rebuilds `occ2` vectors
   every step; `leaderChain` lambdas allocate `out` vectors per call
   (callers reuse buffers, but `std::vector<LeaderObs>` leadersBuf is
   local per step — small). Measured impact unknown (no profiler
   evidence). *Performance-evidence gap, not a correctness issue.*
8. **Angle boundary** `−π` priority flip (§6.8). *Micro-semantic.*
9. **C ABI index-based agent query** (`rdte_agent_state` by position
   in the mutable agents vector): indices shift when finished agents
   are erased each step; a Godot adapter cannot safely poll by index
   across steps without an id-based query. *Integration-contract gap*
   (recorded for roadmap; not changed here).
10. **No network import path**: networks can only be built
    programmatically (builders + C ABI straight lanes). No XML/
    OpenDRIVE/GIS import, no stable external lane/node id mapping
    beyond builder-generated strings. *GAME-RELEVANT gap.*
11. **`Network` mutability after `Simulation` construction**:
    `Simulation::network()` exposes a mutable reference; builders
    assume immutability. Adding lanes after agents spawn invalidates
    scratch sizing assumptions (`occScratch_` sized by lane count —
    actually re-sized each step, so probably safe — **UNVERIFIED**,
    needs a test; flagged rather than claimed).
12. **OTS left-hand traffic is declared but inert**: OTS *does* have a
    per-link `LaneKeepingPolicy{KEEPRIGHT,KEEPLEFT,KEEPLANE}`
    (settable via Java API, OTS-XML `LaneKeeping="KEEPLEFT"`, or
    OpenDRIVE `rule="LHT"`), but this audit grep-verifies
    `getLaneKeepingPolicy()` has **no callers** anywhere, and
    `DefaultConflictRule` hardcodes priority-to-the-right (with a
    `ConflictUtil` TODO "depending on left/right-hand traffic").
    RDTE's operational LHT (network-global `Handedness`) therefore
    *exceeds* OTS behaviour and has no OTS reference to validate
    against — only RDTE self-tests in both handednesses.
13. **Docs overclaimed OTS equivalence in three places** (fixed by
    this audit, §11): sync-acceleration κ (MODELS.md), vehicle-bound
    "MINMAX" citation (MODELS.md), DefaultsNl provenance for the
    pedestrian preset (MODELS.md/README). Each was a formula-level
    claim that source inspection disproved.
14. **OTS-side unverified details** (flagged, not guessed):
    `Estimation`/`Anticipation` formulas, `ChannelFuller` update
    equations, `StochasticDistractionModel` scheduling, where
    `LaneBookkeeping.isInformed()` gates edge checks, `SegmentedCurve`
    clothoid accuracy, TurboRoundabout XML priority values,
    `SplitFraction` no-fraction fallback, `alignStep` callers, and
    the jstats distribution family internals (external dependency,
    not in checkout). None of these change RDTE-side statuses (the
    corresponding RDTE absences are verified), but they bound how
    precisely OTS behaviour *could* be matched in future milestones.

Unresolved (needs decisions — see `docs/ROADMAP_DECISIONS.md`):
whether to match OTS quirks (desired-speed fallthrough, κ in sync)
or keep RDTE corrections; whether perception moves to a
lane-structure model or stays single-path; event-scheduling vs
fixed-step long-term; XML/OpenDRIVE import priority vs builder-first
for the game; thread-safety contract for the C ABI.

## 10. Overall conclusion

RDTE currently is a **working, deterministic, fixed-step microscopic
traffic simulator core** (directed lane network + conflicts, IDM-family
car following with faithful core formulae, LMRS-inspired lane changing,
signals/priority/roundabouts/crossings/stops, six road-user classes,
Dijkstra routing, generators/detectors, fidelity levels, narrow C ABI),
backed by 271 passing assertions (analytic for the IDM kernel,
behavioural for everything system-level) under normal and sanitizer
builds.

RDTE is **not** an OTS port and must not be described as one: the
tactical layer is a simplification (3 of 18 lane-change incentives, no
urgency, no second-lane gap checks, single-path perception, invented
conflict heuristics), PT/OD/assignment/distributions/KPI are absent or
minimal, and entire OTS module families (XML, OpenDRIVE, editor,
animation, web, co-simulation, traffic-control controllers) have no
RDTE counterpart — most deliberately. Semantics match OTS exactly only
in the IDM kernel and the Dynamic-relaxation formula; elsewhere RDTE is
*behaviourally similar* where it interoperates, deliberately different
where OTS is defective or RHT-bound, and absent where OTS is
infrastructure/presentation.

Distance to the intended engine is therefore: close on "playable
deterministic traffic core for a game", far on "reusable, OTS-validated
research-grade engine". The roadmap (`ROADMAP.md`) sequences the
remaining work accordingly: first pin the semantic deviations with
tests and fix the §9 correctness items, then deepen perception/lane-
changing fidelity, then import/demand/KPI, then the Godot integration
contract.

## 11. Documentation corrections made by this audit

The following RDTE doc statements were found unverifiable/incorrect at
source level and have been corrected (documentation-only changes; no
runtime code touched):

1. `docs/MODELS.md` — synchronisation acceleration claimed "κ=0, as in
   OTS LmrsUtil": corrected (OTS leaves claimed κ in effect; RDTE
   forcing κ=0 under Dynamic is a deviation, matrix E5).
2. `docs/MODELS.md` — "bounded by vehicle capability (OTS
   VehicleModel.MINMAX)": qualified (MINMAX has no call site in OTS
   LMRS flow; RDTE always-bounds is deliberate, matrix B3).
3. `docs/MODELS.md` + README provenance — pedestrian preset listed
   under "dimensions/max speeds from OTS DefaultsNl": corrected (no
   OTS pedestrian template exists; truck speed is a Normal
   distribution in OTS, matrix B2).
4. `docs/ARCHITECTURE.md` — "decisions independent of agent iteration
   order": qualified (relaxation/conflict-wait state is written
   during the decision loop; snapshot reads are order-independent,
   writes are not).
5. `docs/PERFORMANCE.md` — "no per-step allocations in hot loop":
   qualified (safety-clamp occupancy rebuilt per step; leader buffers
   are per-step locals).
6. `docs/REFERENCE.md` — added handedness/LaneKeepingPolicy finding
   and audit link; clarified that OTS has no quantitative following-
   model tests to mirror.
7. `README.md` — "Implemented" list qualified (gap acceptance is
   partial re second-lane term; LMRS labelled "LMRS-inspired" already;
   audit linked from status paragraph).

## 12. Completion checklist for this audit (ticket §"Evidence and quality bar")

- [x] RDTE baseline inventory + build/test/sanitizer/example/bench evidence (§2–§3)
- [x] Full OTS module/package inventory with relevance (§4)
- [x] Coverage matrix MD + CSV, granular rows (§5; CSV verified parseable: 82 rows, 11 cols)
- [x] Semantic fidelity for every claimed model family (§6 + matrix rows D–I)
- [x] Test/evidence audit (§7, incl. OTS's own test landscape §7.3)
- [x] Dependency/replacement map (§8, pom-verified)
- [x] Risks/unresolved (§9, incl. OTS-side unverified list)
- [x] Docs corrected where claims could not be verified (§11)
- [x] `ROADMAP.md` + `docs/ROADMAP_DECISIONS.md` written
- [x] CSV parses and matches Markdown matrix (single-source generation)
- [x] Zero runtime/API/build changes (verify with `git status`/`git diff` — see final report)
