# Architecture

## Layers

```text
Units / geometry / RNG            (rdte/units.hpp, geometry.hpp, rng.hpp)
 _driver params + vehicle classes (driver_params.hpp)
Car-following core                (car_following.hpp — pure functions)
Network                           (network.hpp/.cpp — nodes, lanes, conflicts; general conflict generator)
Network import/export           (network_import.hpp/.cpp — RDTE-NETWORK 1 text format, no dependencies)
Routing                         (routing.hpp — Dijkstra over lanes)
Builders                          (builders.hpp, builders_roundabout.cpp)
Traffic control                   (traffic_control.hpp — signals as pure functions of time)
Simulation                        (simulation.hpp/.cpp — agents, stepping, generators, detectors)
C ABI                             (c_api.h/.cpp — narrow stable boundary)
Consumers                         (tests, examples, benchmarks; future Godot adapter)
```

The core depends only on the C++20 standard library. No rendering, game-engine,
XML, or GUI code is in the core. The C++ API is the primary interface; the C ABI
exists for bindings and intentionally exposes a small subset.

## Ownership and lifetime

- `Network` is a value owned by `Simulation` (moved in at construction). After
  construction it should be treated as immutable; builders construct it before
  handing it over. Lane/node references are stable integer ids (`LaneId`,
  `NodeId`, indices into the network vectors).
- `Simulation` owns all agents, generators, traffic lights and detectors.
  Agents are stored in spawn order in a vector; finished agents are removed at
  the end of the step in which they finish. Agent ids are monotonically
  increasing and stable for the agent's lifetime.
- Behavioural state (relaxation T/kappa, lane-change progress, conflict-wait
  records) lives on the agent value. There is no global mutable state and no
  shared parameter bag mutated by models (a deliberate departure from OTS's
  claimed/overridden `Parameters`).

## Stepping contract

`Simulation::step()` advances the simulation by a fixed `dt` (default 0.5 s,
matching the OTS default model step). The ordering inside a step is fixed:

1. **Generators** whose departure time has arrived try to spawn (entry-gap
   check against current agent positions).
2. **Snapshot**: an immutable copy of every agent's booked lane, position,
   speed, length, class and lane-change state is taken; per-lane occupancy
   lists are built sorted by longitudinal position.
3. **Decisions**: every agent decides acceleration and lane-change
   initiation/cancellation *from the snapshot only*. Snapshot reads are
   therefore independent of agent iteration order. Caveat (audit finding):
   relaxation state and conflict-wait records are written during the
   decision loop and read by later agents in the same step (all-stop
   ordering), so full order-independence does not hold today — results
   are deterministic under the fixed iteration order. See
   `docs/audits/OTS_COVERAGE_AUDIT.md` §9 item 4.
4. **Integration**: accelerations are integrated ballistically
   (`s += v·dt + ½·a·dt²`, clamped so speed cannot go negative within the
   step); lane-change progress advances (booking switches lane at progress
   ≥ 0.5, "edge" bookkeeping); agents crossing a lane end move to their
   navigation successor (route successor if routed, else straightest).
5. **Safety clamp** (optional, on by default): any remaining same-lane
   overlaps are resolved front-to-back and counted in stats. This is an
   emergency layer for a game engine; well-behaved scenarios should never
   trigger it, and tests assert that.
6. Finished agents are removed; time advances by `dt`.

Signal colours are pure functions of simulation time (program + offset), so
signal state has no scheduling-order ambiguity.

## Agent representation

- Longitudinal position `s` is the **front bumper** position along the booked
  lane. An agent occupies `[s − length, s]`. Net gap to a leader is
  `leaderRear − egoFront` along the perceived path.
- Perception follows the agent's route (or straightest-successor chain),
  across lane boundaries, up to the look-ahead distance, and is
  branch-aware at genuine downstream forks (successor lanes without
  pairwise conflicts): leaders on every fork branch are considered,
  closest first; at the ego's own booked lane the single committed
  successor is used, so a stopped vehicle on a diverging branch cannot
  halt the ego forever. Adjacent-lane positions are mapped by true
  geometric projection onto the target centreline.
- Lane changes are one lane at a time, over `lcDur` seconds, booked on the
  origin lane until progress ≥ 0.5. While changing, the agent follows leaders
  in both lanes. A lane change is cancelled before the edge if a vehicle is
  alongside in the target lane.

## Fidelity levels

With `SimulationConfig::fidelity.enabled` and a focus point set, agents are
classified per step by distance to the focus: High (every step, full
perception), Medium (decisions every N steps, capped perception), Low
(decisions every M steps, capped perception, voluntary lane changes off —
mandatory route lane changes still happen). Between decisions the last
acceleration is held. This is the hook a game uses to scale agent counts;
the default (disabled) is full fidelity for everyone.

## Determinism

- Fixed-step integration, snapshot decisions, id-ordered iteration.
- Randomness only through `Rng` streams seeded by `(seed, streamId)`;
  generator streams are independent of each other and of agent count.
- Same seed + same scenario ⇒ bit-identical trajectories (tested).

## Threading contract

A single `Simulation` (and a single C ABI `rdte_sim`) instance is **not**
internally synchronized: all calls on one instance must be serialized by
the caller (e.g. the game main thread). Distinct instances share no
mutable state and may be stepped concurrently from different threads —
verified by `testThreadingContract` (concurrent instances are
bit-identical to sequential runs). This contract is stated in
`include/rdte/c_api.h` and is part of the M7 adapter contract.

## Known limitations (current)

- Perception is branch-aware at downstream forks and second-lane lane
  changers are checked in gap acceptance, but OTS's full lane-structure
  reachability (provenance-tracked `ALL_BRANCHES` perception categories)
  is approximated by the snapshot queries (see MODELS.md).
- OD demand is per-cell exponential with Dijkstra routes (no equilibrium
  assignment or time-varying OD matrices); scheduled PT is a deterministic
  timetable with dwell stops (no passenger model) — deliberate game-fidelity
  simplifications, see MODELS.md.
- Junction approaches support multiple lanes with lane-specific movements
  (see NETWORK.md), but turning connectors all enter the exit lane with the
  same index-from-slow as the approach lane (no lane-choice optimisation on
  exit).
- Lane-change lateral motion is a smooth interpolation for rendering
  queries; longitudinal behaviour during the change uses both-lane following.
- Pedestrians move along footpath lanes and cross roads via registered
  crossings; free-form walking areas / desire lines are not modelled.
- No car–car collision physics beyond the safety clamp; overlaps are
  prevented by behaviour, not resolved physically.
- Bus-stop departure priority (OTS `BUS_STOP` conflict rule) is not
  modelled; a dwelling bus/kombi blocks its lane and traffic follows it.
