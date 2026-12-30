# Road network and handedness

## Model

The authoritative network is a directed lane graph:

- **Nodes** (points) and **lanes** (directed, polyline centreline in the
  direction of travel, arc-length `s` from 0 at the start).
- Each lane has width, lateral offset (signed, + = left of its direction of
  travel), kind (road, bus lane, bicycle path, footpath, shoulder,
  connector), link priority, allowed vehicle classes, an optional speed
  limit (with enforced flag), and lists of successors, predecessors, and
  physical left/right neighbours with legal lane-change flags per side
  (stripe permeability).
- **Conflicts** are registered pairs of longitudinal positions on two lanes
  where paths cross or merge, each side carrying a priority
  (`Priority`, `Yield`, `Stop`, `AllStop`, `Split`).

`Network::validate()` checks id uniqueness, references, length/centreline
agreement, neighbour reciprocity and conflict ranges.

## Handedness (first-class)

`Handedness::Right` (default) and `Handedness::Left` (Zimbabwe) are network
configuration. Handedness **never mirrors geometry after the fact**; it
derives, everywhere:

- **Slow side**: right-hand traffic → slow lane is the rightmost lane;
  left-hand traffic → leftmost. Drives stay-on-slow-lane behaviour and
  per-class lane restrictions.
- **Overtaking side**: the opposite of the slow side.
- **Two-way road construction**: which physical side each direction's lanes
  occupy (eastbound on the south side in RHT, north side in LHT, for an
  east–west road).
- **Uncontrolled priority**: priority-to-the-right in RHT, mirrored to
  priority-to-the-left in LHT (`defaultConflictPriorities`, mirroring OTS
  `DefaultConflictRule`).
- **Roundabout circulation**: counter-clockwise (RHT) / clockwise (LHT).

All integration tests run in both handednesses where relevant.

## Junctions

`buildFourWayJunction` creates four approach and four exit lanes plus one
**connector lane per movement** (straight polylines, quadratic-Bézier turns)
through the junction box. Conflicts are auto-detected from connector
polyline intersections:

- crossings → handedness-aware default priorities from link priorities;
- merges into a shared exit → straight movement has priority over turning;
- shared entries → `Split` conflicts (no yielding).

Optional two-phase traffic lights (EW/NS programs with yellow and all-red)
are returned in the builder result and added to the simulation.

With `lanesPerApproach > 1`, each arm has parallel approach/exit lanes with
lane-specific movements: the slow lane may straight-on and turn toward the
slow side, the fastest lane straight-on and turn toward the overtaking
side, middle lanes straight-on only. Per-arm approach priorities can also
be set (priority road vs yielding side roads). Bus/kombi stops are
`StopArea`s on a lane: serving vehicles stop at the stop line and dwell for
a configured time (once per stop), blocking their lane meanwhile.

`buildRoundabout` creates entry/exit connectors tangent to a circulating
carriageway split into arc lanes, with entry-merge conflicts
(entry `Yield`, circulating `Priority`) and the correct circulation
direction per handedness. Entry vehicles stop before the merge if
circulating traffic is approaching; circulating traffic never yields to
entries.

## Priority / yield / stop semantics in the simulation

For a conflict ahead within perception distance, an agent stops (via IDM
stopping so its front bumper halts before the near edge of the conflicting
path — centreline point minus a clearance of half the other lane's width
plus half its own width plus 0.5 m) when:

- `Yield`: a conflicting agent is approaching the conflict (within the
  approach window) or inside it;
- `Stop`: as Yield, and always the first time (must come to a stop; then
  proceeds when clear);
- `AllStop`: as Stop, with first-stopped (then lowest id) going first;
- `Priority`: only if a conflicting agent is already *inside* the conflict
  point vicinity (emergency protection). A vehicle merely stopped at a
  yield line does **not** trigger this — otherwise priority and yielding
  vehicles deadlock each other (a bug found by the pedestrian-crossing test).

Conflicts are evaluated on the booked lane **and** on the navigation
successor lane, and conflicting traffic is also detected on feeder
(predecessor) lanes by along-path distance, so vehicles yield *before*
entering a junction box instead of stopping nose-to-nose inside it
(a deadlock found in signalised opposing-turn traffic). A conflicting
vehicle counts as "active" only if it is moving toward the point or inside
its vicinity; a vehicle stopped before the point (at a yield entry or a
red light) is waiting, not blocking. A vehicle already inside the
clearance zone is *committed* and proceeds through rather than stopping
inside the crossing. Remaining cyclic-yield deadlocks (four vehicles
arriving simultaneously) are broken deterministically: when ego and all
conflicting vehicles are stopped, the longest-waiting vehicle goes first.

Pedestrian crossings register a `PedestrianCrossing` conflict with the
pedestrian holding `Priority`; vehicles `Yield`/`Stop` to a pedestrian
inside or approaching the crossing area.

## Network interchange (M3, decision D2 = native neutral format)

Networks can be loaded from / saved to the dependency-free, line-oriented
`RDTE-NETWORK 1` text format (`include/rdte/network_import.hpp`):

- External ids for nodes, lanes and conflicts are preserved verbatim
  (the Red Dust contract); `exportNetworkText` → `parseNetworkText`
  round-trips ids, topology, handedness and geometry at full double
  precision (tested on builder-made junctions in both handednesses and a
  roundabout, which then simulate with 0 safety interventions).
- Handedness is file configuration (`handedness left|right`), never baked
  into geometry. Per-class speed limits, stripe permeability, lateral
  offsets and explicit conflicts are all representable.
- Malformed input fails explicitly: every problem is reported with its
  line number and **no partial network is returned** — unknown references,
  duplicate ids, missing centreline points and unknown directives are
  errors, never silent drops.
- `generateconflicts` runs the general conflict generator (M2/C6) for
  arbitrary lane networks: centreline segment intersections between
  non-neighbour lanes become Crossing/Merge/Split conflicts with
  handedness-aware default priorities; normal successor continuations are
  skipped. Converters from OpenDRIVE/OTS-XML/city data are expected to emit
  this format; the engine stays dependency-free.
- Curve fidelity: lanes store polylines. Converters sample native curves
  to points at import time; RDTE provides the samplers
  (`sampleQuadraticBezier`, `sampleCubicBezier`, `sampleClothoid` in
  `geometry.hpp`, the OTS Bezier/clothoid analogues) with explicit segment
  counts so fidelity is a testable choice.

## Routing

`findRoute` is Dijkstra over lanes: successor edges cost the successor's
length; legal lane-change edges cost a penalty (25 m default). Routes are
inclusive lane sequences; agents follow route successors when available
(otherwise the straightest successor) and start mandatory lane changes
toward the lane that leads to their route successor.
