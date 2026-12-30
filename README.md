# Red Dust Traffic Engine

**A native C++ traffic simulation engine inspired by OpenTrafficSim.**

Red Dust Traffic Engine is an independent, reusable simulation framework being developed to power realistic road traffic and other transportation systems in the Red Dust open-world game.

The project aims to bring established traffic-flow research and microscopic simulation models into a modern, portable native engine suitable for real-time applications, games, transportation simulations and research.

Rather than mechanically porting an existing Java framework, the engine reimplements relevant simulation concepts and algorithms using native C++ architecture, with an emphasis on performance, deterministic execution, extensibility and integration flexibility.

> **Development status:** Roadmap M1–M7 complete (see "Implemented" below and the evidence ledger in [`ROADMAP.md`](ROADMAP.md)). The simulation core is C++20 with no third-party dependencies: directed lane networks with junctions, roundabouts and pedestrian crossings; network import/export (`RDTE-NETWORK 1`) with a general conflict generator; IDM/IDM+ car following with LMRS-style relaxation, Desire/Urgency aggregation, gap acceptance and lane changing; OD demand and scheduled PT; detectors/KPI/replication; traffic lights and priority conflicts; nine road-user classes; deterministic fixed-step simulation with fidelity levels; and a versioned C ABI (v3) with stable id-based state export for the Godot adapter contract. Left-hand traffic is exercised by the test suite alongside right-hand traffic. **Coverage audit (ticket 001):** RDTE is *not* an OTS port — see [`docs/audits/OTS_COVERAGE_AUDIT.md`](docs/audits/OTS_COVERAGE_AUDIT.md) and the coverage matrix for exactly what matches OTS and what deliberately differs.

---

## Vision

Most game traffic systems prioritise visual activity over realistic traffic behaviour. Vehicles follow scripted paths, intersections rely on simplistic rules, and road users often behave independently of the actual road network.

Red Dust Traffic Engine aims to provide a more substantial foundation.

The objective is to simulate transportation as an interconnected system in which road geometry, lane topology, vehicle behaviour, traffic controls and interactions between road users determine how traffic evolves.

The engine is designed to support everything from individual vehicle interactions to large-scale road networks containing different classes of road users.

## Core Objectives

- **Realistic behaviour:** Implement established microscopic traffic models and meaningful interactions between road users.
- **Native performance:** Build a portable C++ simulation core suitable for real-time applications.
- **Deterministic simulation:** Provide explicit simulation advancement and reproducible execution.
- **Extensibility:** Support different vehicle types, road users, behavioural models and traffic-control systems.
- **Platform independence:** Keep the simulation core independent of any particular game engine or rendering framework.
- **Scalability:** Support different simulation fidelity levels according to agent relevance and computational requirements.
- **Research-informed engineering:** Use established traffic simulation systems and literature as references rather than reinventing already-understood behaviour.

## Simulation Capabilities

The long-term engine architecture is intended to cover the following areas.

### Road Network

A structured representation of transportation infrastructure, including:

- Directed road lanes and lane connectivity.
- Multi-lane roads and lane transitions.
- Junctions and intersections.
- Routes and network navigation.
- Merges, diverges and roundabouts.
- Pedestrian crossings and dedicated road-user infrastructure.
- Configurable traffic handedness.

The road network is authoritative. Vehicle movement, routing and traffic interactions must derive from consistent network topology rather than independent path representations.

### Vehicle Simulation

Support for microscopic vehicle movement and interaction, including:

- Vehicle state and movement.
- Acceleration and deceleration.
- Car-following behaviour.
- Lane-changing decisions.
- Vehicle interactions and collision avoidance.
- Route progression.
- Different vehicle classes and behavioural characteristics.

### Traffic Behaviour Models

The engine draws inspiration from established traffic simulation research, particularly OpenTrafficSim.

Models and concepts under investigation include:

- Intelligent Driver Model (IDM).
- IDM+.
- Lane-changing models such as LMRS.
- Gap acceptance.
- Junction priority and conflict resolution.
- Traffic-light responses.
- Interaction between different road-user classes.

Models will be independently implemented and validated rather than assumed correct simply because their reference implementations exist.

### Road Users

The intended simulation framework extends beyond private cars.

Supported road-user categories are expected to include:

- Cars.
- Buses and minibuses.
- Trucks.
- Motorcycles.
- Bicycles.
- Pedestrians.

Different categories can have specialised movement and behavioural models while sharing appropriate common simulation infrastructure.

### Traffic Control

The engine is intended to support:

- Signalised intersections.
- Unsignalised intersections.
- Priority-based junctions.
- Roundabouts.
- Pedestrian crossings.
- Bus stops and other specialised stopping areas.
- Lane restrictions and traffic-control states.

### Simulation Runtime

The simulation runtime is designed around explicit control of simulation time.

Important objectives include:

- Predictable simulation stepping.
- Controlled event scheduling.
- Deterministic random streams where required.
- Reproducible scenarios.
- Efficient agent updates.
- Configurable simulation fidelity.
- Performance measurement and profiling.

The engine should be capable of advancing independently of rendering and presentation.

---

## Architecture

The project is being developed as a standalone native C++ engine.

Its architecture is intended to separate simulation concerns from platform-specific integration.

```text
Red Dust Traffic Engine
│
├── Core
│   ├── Simulation Runtime
│   ├── Time and Events
│   ├── Units and Mathematics
│   └── Randomness
│
├── Network
│   ├── Road Networks
│   ├── Lanes
│   ├── Junctions
│   └── Routes
│
├── Agents
│   ├── Vehicles
│   ├── Pedestrians
│   ├── Bicycles
│   └── Other Road Users
│
├── Behaviour
│   ├── Car Following
│   ├── Lane Changing
│   ├── Gap Acceptance
│   └── Agent Interactions
│
├── Traffic Control
│   ├── Traffic Signals
│   ├── Junction Priority
│   └── Crossing Management
│
├── Integration
│   ├── Native API
│   └── Platform Adapters
│
└── Validation
    ├── Unit Tests
    ├── Behaviour Tests
    ├── Reference Scenarios
    └── Benchmarks
```

This is a conceptual architecture, not a claim that every listed module already exists.

## Engine Independence

The core simulation must not depend on Godot, Unity, Unreal Engine or any other presentation framework.

Game engines and external applications should interact with it through explicit interfaces.

Godot integration is an important intended use case, but it should remain an adapter around the simulation core rather than a dependency of the engine itself.

## Left-Hand Traffic

Left-hand traffic is a first-class requirement.

The engine must support different traffic conventions through its network and behavioural configuration rather than assuming that all roads operate under right-hand traffic rules.

This is particularly important for Red Dust, whose initial world is based on Zimbabwe.

---

## OpenTrafficSim

The project uses [OpenTrafficSim](https://github.com/averbraeck/opentrafficsim) as a major technical reference.

OpenTrafficSim is an open-source multi-level traffic simulation framework developed in Java. Its models, domain abstractions, simulation concepts and validation scenarios provide a substantial foundation for understanding established traffic simulation approaches.

Red Dust Traffic Engine is not intended to be a Java compatibility layer.

Instead, relevant concepts are being redesigned and implemented in native C++, replacing infrastructure tied to the original Java ecosystem where a native alternative is more appropriate.

The reference repository is cloned temporarily during autonomous development. It is not maintained as a permanent submodule or included wholesale in this repository.

**Original project:** https://github.com/averbraeck/opentrafficsim

---

## Technology

| Component | Technology |
|---|---|
| Primary language | C++ |
| Primary build target | Native library |
| Reference implementation | OpenTrafficSim (Java) |
| Initial integration target | Godot |
| Intended platforms | Linux, Windows, Android/ARM64 |
| Testing | Automated native tests |
| Performance evaluation | Native benchmarks and profiling |

The core should remain portable and independently buildable.

CMake ≥ 3.20 with a C++20 compiler; no third-party dependencies.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/rdte_scenario   # headless left-hand-traffic junction scenario
./build/rdte_bench 500 1000
```

Design documentation: [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md),
[`docs/MODELS.md`](docs/MODELS.md), [`docs/NETWORK.md`](docs/NETWORK.md),
[`docs/REFERENCE.md`](docs/REFERENCE.md), [`docs/BUILDING.md`](docs/BUILDING.md).

## Implemented

- Directed lane network: nodes, lanes (width, kind, per-class access, speed
  limits), successors/predecessors, legal neighbours, conflicts, validation.
- Builders: two-way roads and road chains, four-way junctions with
  per-movement connectors and auto-detected conflicts, roundabouts,
  pedestrian crossings. Handedness (left/right) is network configuration.
- Behaviour: IDM / IDM+ / IDM+multi car following with OTS defaults;
  dynamic/LMRS/static headway relaxation; relaxed and informed gap
  acceptance including the second-lane-changer term; Desire/Urgency
  aggregation (mandatory max, voluntary sum, thetaV/lambda_v) with
  urgency-fed courtesy/sync floors, desire-drop cancellation,
  START_AND_EDGE low-speed lane booking and branch-aware fork perception;
  route/speed/stay-on-slow-lane incentives; speed-limit transitions;
  traffic-light stopping (incl. yellow dilemma rule); yield/stop/all-stop
  conflict handling with junction-box entry discipline; bus/kombi stops
  with dwell times and scheduled PT timetables.
- Road users: car, bus, kombi (minibus), truck, motorcycle, bicycle,
  pedestrian, van, emergency and moped presets with per-class
  capabilities and lane restrictions.
- Demand: typed distribution samplers (normal/lognormal/triangular/
  uniform/exponential/discrete) on independent RNG streams, generator
  headway kinds with per-spawn speed variation, and OD demand cells with
  Dijkstra routes (unreachable destinations fail explicitly).
- Network interchange: dependency-free `RDTE-NETWORK 1` import/export with
  stable external ids, handedness as configuration, line-numbered
  diagnostics (no partial networks), a general conflict generator for
  arbitrary lane networks, and Bezier/clothoid curve samplers.
- Runtime: deterministic fixed-step simulation (snapshot-based decisions),
  generators/OD/PT with seeded streams, detectors with speed/occupancy
  measurements, region indicators, completed-trip KPI (travel time,
  delay, stops), replication/warm-up helper, three fidelity levels by
  distance to a focus point (bounded-error tested), safety clamp with
  counters, and a documented single-instance threading contract.
- Integration: C++ API plus a versioned C ABI v3 (`include/rdte/c_api.h`):
  stable id-based agent state with heading, braking-light and indicator
  export, stable lane ids, traffic-light/generator access, and
  network-file creation; optional shared library. A headless Godot-
  consumer example (`examples/godot_consumer.cpp`, C ABI only) plus
  `adapters/godot/README.md` form the M7 adapter contract evidence —
  Godot itself is never a core dependency.
- Validation: 480-test suite (analytic IDM/aggregation checks, platooning,
  braking, signals, junctions/roundabouts/imports in both handednesses,
  OD/PT, KPI/replication, threading, C ABI) passing on GCC 15.2 and
  Clang 21 (incl. ASan+UBSan), headless scenario and consumer examples,
  and highway/junction benchmarks with recorded machine/compiler.

---

## Development Philosophy

The engine is developed with several architectural principles:

1. **Models before visualisation:** Simulation correctness must not depend on how agents are rendered.
2. **Explicit contracts:** Network, agent, simulation and integration interfaces should be well-defined.
3. **No unnecessary reinvention:** Established algorithms should be studied and reused conceptually where appropriate.
4. **Native implementation:** Java infrastructure should not be mechanically reproduced when a better C++ design exists.
5. **Evidence over assumptions:** Behaviour, correctness and performance claims require tests or measurements.
6. **Independent evolution:** The engine should remain useful outside Red Dust.
7. **Continuous improvement:** Development is ongoing, with architecture, implementation, testing and optimisation progressing together.

---

## Intended Applications

Although Red Dust is the primary initial consumer, the engine is intended to have broader applications:

- Open-world games.
- Driving and transportation simulations.
- Urban mobility simulations.
- Traffic-flow research.
- Road-network visualisation.
- Autonomous transportation experiments.
- Large-scale agent-based simulations.

The separation between simulation and presentation is intended to make these applications possible without duplicating the underlying traffic engine.

---

## [LICENSE](LICENSE)

Third-party dependencies and incorporated components retain their respective licensing requirements.
