# Godot adapter (consumer side of M7)

RDTE's core never depends on Godot. This directory documents the consumer
adapter contract: a Godot GDExtension (godot-cpp) module that wraps the C ABI
in `include/rdte/c_api.h` and feeds a `Node3D` scene. The identical call
pattern is compiled and tested headlessly as `examples/godot_consumer.cpp`
(`rdte_godot_consumer`, registered with CTest) — that program is the verified
contract evidence; the GDExtension binding itself requires the Godot SDK and
is therefore **not built in this repository's CI** (stated honestly rather
than shipping uncompiled binding code as if verified).

## Lifecycle mapping

| Godot side | C ABI side |
|---|---|
| scene `_ready()` | `rdte_create(dt, handedness)` or `rdte_create_from_network_file(path, dt)` |
| network authoring | `rdte_add_straight_lane`, `rdte_lane_successor`, `rdte_lane_*_neighbour` (or an imported `RDTE-NETWORK 1` file with stable ids) |
| signals / demand | `rdte_add_traffic_light`, `rdte_add_generator` |
| spawn (traffic ambience) | `rdte_spawn_ex(sim, lane, s, speedKmh, class, externalId)` — keep the returned id as the render node's key |
| `_process(delta)` | accumulate real time; call `rdte_step(sim, n)` per whole fixed `dt`; poll each live agent **by id** with `rdte_agent_state_ext` |
| `_exit_tree()` | `rdte_destroy(sim)` |

## Render-state mapping (per agent id, per frame)

`rdte_agent_state_ext` exports everything a renderer needs, keyed by the
stable id returned at spawn (never by list index — indices shift when agents
finish):

- position: `outWorldX/outWorldY` (metres, world frame) → node position
  (map engine axes in the adapter, e.g. Godot X/Z from RDTE X/Y);
- orientation: `outHeadingRad` (atan2 convention) → node yaw;
- speed/class/lane: HUD/gameplay logic, doors, lights;
- braking lights: `outBrakingLights` (1 = on, OTS `VehicleModel` rule);
- turn indicator: `outIndicator` (0 off, 1 left, 2 right, on while changing lane).

When the id query starts returning 0 ("not active"), free the render node —
that is the finished-agent cleanup path, exercised by the headless consumer.

## Threading

One `rdte_sim` instance is **not** internally synchronized: create, spawn,
step and query on the same instance must be serialized (in practice: the
Godot main thread in `_process`). Distinct instances share no mutable state
and may run on different threads concurrently (verified by the
`testThreadingContract` test: concurrent instances are bit-identical to
sequential runs). `rdte_destroy` must not race other calls on the instance.

## Building the GDExtension (outside this repo's CI)

1. Build RDTE as a shared library: `cmake -DRDTE_BUILD_SHARED=ON` →
   `librdte.so` / `rdte.dll`, with symbols from `include/rdte/c_api.h`
   (`rdte_abi_version()` must report ≥ 3).
2. Create a godot-cpp GDExtension module whose `_process` implements the
   accumulator + id-polling loop above (see `examples/godot_consumer.cpp`
   for the exact, tested sequence) and whose node spawning/despawning is
   driven by the id-query results.
3. Ship the shared library next to the extension; load it in
   `_ready()` via `rdte_create_from_network_file("<world>.rdte-network", dt)`
   so geography, stable lane/node ids and handedness come from the file.

## Verification status

- Headless consumer (`rdte_godot_consumer`): **built and passing** (Release,
  Clang, ASan/UBSan), including the imported-network-file path.
- GDExtension binding against a real Godot SDK/editor: **not yet built** —
  no Godot SDK is available in this environment. The binding is a thin
  Godot-side wrapper around the verified ABI call pattern above.
