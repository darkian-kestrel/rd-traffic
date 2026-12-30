# OpenTrafficSim reference

The OTS checkout used during development is a temporary reference tree
provided by the workflow (`OTS_DIR`), at commit:

```text
9be2a259d3fe27447bb5a5976463d25b55b04166
```

No OTS source is vendored into this repository. Algorithms and parameter
values were studied and independently reimplemented in C++.

## Modules inspected

| OTS module | What was taken from it |
|---|---|
| `ots-base` (`ParameterTypes`) | Default parameter values and validation constraints (a, b, bCrit, b0, s0, T/Tmin/Tmax, tau, …) |
| `ots-road` tactical/following (`AbstractIdm`, `Idm`, `IdmPlus`, `IdmPlusMulti`) | IDM free term, dynamic desired headway with κ, interaction terms, desired-speed/headway models |
| `ots-road` `lmrs` (`Relaxation`, `GapAcceptance`, `LmrsUtil`, `IncentiveRoute`, `IncentiveSpeedWithCourtesy`, `LmrsParameters`) | Dynamic relaxation level formula, informed/relaxed gap acceptance, synchronization acceleration, route-desire formula, desire thresholds, vGain |
| `ots-road` `CarFollowingUtil` | stop-at-object, constant-deceleration stop, `approachTargetSpeed` virtual-vehicle construction |
| `ots-road` network (`Lane`, `CrossSectionLink.Priority`, speed limits) | lane successor/neighbour concepts, link priority enum, lane vs GTU-type speed limits |
| `ots-road` conflict (`ConflictPriority`, `DefaultConflictRule`) | priority outcomes and the heading-difference rule (handedness-mirrored here; OTS is right-hand only) |
| `ots-road` traffic lights | colour set (red/yellow/green/pre-green/black), turn-on-red concept |
| `ots-core` definitions (`DefaultsNl`) | vehicle dimensions/max speeds per class |
| `ots-road` `VehicleModel` | min/max acceleration bounding, braking-light rule |
| `ots-road` `LaneBookkeeping` | bookkeeping policies (we use edge-at-½; see MODELS.md) |
| tests (`CarTest`, `LaneTest`, …) | scenario shapes and sanity expectations (re-expressed natively). Note (audit): OTS has no `IdmTest` and no golden outputs; RDTE's analytic IDM tests are stronger than OTS's own following tests |

## Infrastructure deliberately replaced

- **DSOL event scheduling** → explicit fixed-step simulation with an
  immutable perception snapshot per step (deterministic, game-loop friendly).
- **DJUNITS** → small SI value types (`Length`, `Speed`, `Acceleration`,
  `Duration`) with identical SI semantics.
- **OTS `Parameters` claimed/overridden bag** → per-agent value parameters
  plus explicit relaxation state on the agent; no hidden mutation.
- **Perception categories / lane-structure reachability** → lane occupancy
  lists plus a leader-chain search along the navigation path (simplification
  documented in ARCHITECTURE.md).
- **Java GUI/animation/XML/OpenDRIVE/editor modules** → not ported; the
  native builders + C ABI are the integration surface for now.
- **OTS right-hand traffic assumptions** → `Handedness` configuration
  (slow/overtaking side, uncontrolled priority side, roundabout direction).
  Audit refinement: OTS does declare a per-link `LaneKeepingPolicy`
  (KEEPLEFT via Java/XML/OpenDRIVE `rule="LHT"`), but nothing in the
  audited checkout reads it, and `DefaultConflictRule` hardcodes
  priority-to-the-right — so RDTE's operational LHT exceeds OTS.
  Full evidence: `docs/audits/OTS_COVERAGE_AUDIT.md` (ticket 001).

## Licensing

OpenTrafficSim is BSD-style licensed (TU Delft). This project reimplements
published model equations and uses OTS default parameter values; it does not
copy OTS Java source. See the repository-root `LICENSE` file and the OTS
license page referenced from the upstream README.
