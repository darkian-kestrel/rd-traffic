# Behaviour models

All formulas below were re-derived from the OTS reference sources named in
[REFERENCE.md](REFERENCE.md) and reimplemented as pure functions in
`include/rdte/car_following.hpp`. Parameter defaults are OTS defaults.

## Car following: IDM, IDM+, IDM+multi

From `AbstractIdm`, `Idm`, `IdmPlus`, `IdmPlusMulti`:

- Free term: `a_free = a · (1 − (v/v0)^δ)`, floored at `−b0`.
- Desired headway: `s_des = s0 + v·T` (T possibly relaxed, see below).
- Dynamic desired headway:
  `s* = max(s0, s_des + v'·Δv / (2·√(a·b)))` with `Δv = v − v_lead` and
  `v' = v` if `Δv < 0`, else `v' = (1−κ)·v + κ·Δv`.
- IDM interaction: `a_int = −a·(s*/s)²`, total `a_free + a_int`.
- IDM+ interaction: `a_int = a·(1 − (s*/s)²)`, total `min(a_free, a_int)`.
  **IDM+ is the default** (as in OTS LMRS).
- IDM+multi: for leaders `i = 1..n`, desired headway scaled by `i`, effective
  distance reduced by intermediate vehicle lengths; take the minimum
  interaction term.
- Non-positive first gap ⇒ acceleration `−∞` (then bounded by the vehicle).
- Desired speed: minimum of lane limit × `fSpeed` and GTU-type limit ×
  `fSpeedGtu` (factors capped at 1.0 when the limit is enforced), else
  `fSpeed × 130 km/h`; always capped by the vehicle's maximum speed
  (and by an optional per-agent desired-speed override). Documented
  deviation: OTS `AbstractIdm` as written falls through to the no-limit
  default when a GTU-type limit is present, ignoring the lane limit
  (masked in OTS defaults because truck max speed ≈ type limit); RDTE
  implements the intended min-of-limits semantics. Lanes may also carry
  per-class speed limits (`speedLimitsByClass`, cf. OTS `LaneSpeedLimits`).

### Defaults (OTS `ParameterTypes` / `AbstractIdm` / `LmrsParameters`)

| param | default | meaning |
|---|---|---|
| `a` | 1.25 m/s² | max desired acceleration |
| `b` | 2.09 m/s² | comfortable deceleration |
| `bCrit` | 3.5 m/s² | critical deceleration (yellow-light decision) |
| `b0` | 0.5 m/s² | adjustment deceleration cap on free term |
| `s0` | 3.0 m | standstill gap |
| `T` / `Tmin` / `Tmax` | 1.2 / 0.56 / 1.2 s | desired headway time |
| `tau` | 25 s | headway relaxation time |
| `delta` | 4 | free-term exponent |
| `kappa` | 0 | speed-difference relaxation sensitivity |
| `fSpeed`, `fSpeedGtu` | 1.0 | limit adherence factors |
| `lcDur` | 3 s | lane-change duration |
| `t0` | 43 s | mandatory lane-change look-ahead time |
| `lookahead` | 295 m | perception distance |
| `dFree`/`dSync`/`dCoop` | 0.365/0.577/0.788 | LMRS desire thresholds |
| `vGain` | 69.6 km/h | speed-advantage at full desire |
| `vCong` | 60 km/h | congestion threshold |

Validation enforces OTS's constraints (`0 < b0 < b < bCrit`, `0 < Tmin < Tmax`,
threshold ordering).

## Relaxation (headway adaptation after disturbances)

Three modes mirroring OTS `Relaxation` (`Dynamic` default, `Lmrs`, `Static`):

- **Dynamic**: on acquiring a new leader, the relaxation level κ is set from
  the required level that makes the dynamic desired gap fit the available
  gap (`requiredRelaxationLevel`, transcribed from
  `Relaxation.DYNAMIC`):

  `s*(k=0) = s0 + v·Tmax + v·Δv/(2b)`, `s*(k=1) = s0 + (Δv<0 ? v : Δv)·Δv/(2b)`,
  `k_req = (s*(0) − s) / (s*(0) − s*(1))` (`+∞` if `s < s0`).

  Then `T = (1−κ)·Tmax`, and κ/T relax back toward normal with time constant
  `tau`. This is also the gap-safety test used by relaxed gap acceptance.
- **Lmrs**: `T` interpolates `Tmin..Tmax` by desire.
- **Static**: `T = (1−rel)·Tmax`.

## Gap acceptance

- **Relaxed** (default with Dynamic relaxation): a gap is safe iff
  `requiredRelaxationLevel ≤ desire` for both the target-lane leader
  (ego following) and the target-lane follower (follower following ego),
  and no vehicle is alongside.
- **Informed**: threshold `−b·desire`; the ego's synchronization acceleration
  to the target leader and the follower's synchronization acceleration to
  the ego must both be ≥ threshold (synchronization = car following with
  relaxed T). Deviation found by the coverage audit: RDTE forces κ=0
  under Dynamic relaxation, whereas OTS `LmrsUtil.synchronizationAcceleration`
  only overrides T and leaves the claimed κ in effect — see
  `docs/audits/OTS_COVERAGE_AUDIT.md` matrix E5 and ROADMAP M1.

## Accelerations composed per step

The tactical acceleration is the minimum of:

- car following on the current lane (and target lane while changing);
- stopping for a red light / an unscramblable yellow (required decel over
  distance−s0 ≤ `bCrit` ⇒ stop, else proceed);
- yielding/stopping at conflicts (see NETWORK.md);
- approaching a lower speed limit ahead (`approachTargetSpeed`: virtual
  vehicle at `vTar²/v` placed one equilibrium headway beyond the boundary,
  as in OTS `CarFollowingUtil`);
- synchronization/courtesy: followers in a target lane decelerate for a
  lane changer with desire ≥ `dCoop` whose rear is ahead of them.

The result is bounded by vehicle capability (`maxAcceleration`/
`minAcceleration`). Note (audit finding): OTS `VehicleModel.MINMAX`
exists but has no call site in OTS's LMRS flow (effective OTS bound is
only a −100 m/s² plan clamp), so RDTE's always-bound behaviour is a
deliberate game-engine deviation, not OTS-effective semantics — see
audit matrix B3. The braking-light empirical rule is implemented as a
utility (`brakingLightsOn`) but is not yet wired into agent state.

## Lane-change incentives (LMRS-inspired, simplified)

- **Route** (mandatory): desire to leave a lane follows OTS
  `IncentiveRoute.getDesireToLeave`: `max(1 − x/(n·x0), 1 − (x/v)/(n·t0))`
  clamped to [0,1], where `x` is distance remaining before the lane ends,
  `n` the number of lane changes required. Here `n = 1` (one lane at a time);
  the need is detected when the route's next lane is the adjacent lane or a
  successor of it.
- **Speed**: if impeded by a slower current-lane leader, desire from the
  speed advantage in the target lane: `aGain·(vTarget − vCur)/vGain`
  (OTS `IncentiveSpeedWithCourtesy`; its congestion asymmetry toward the
  slow side is generalised by handedness instead of OTS's geometric right).
- **Stay on slow lane**: a returned desire (0.7) toward the handedness slow
  side when not currently overtaking and the slow lane is not much slower.
  This is what makes overtaking side handedness-aware.
- Class restrictions: trucks/buses/kombis may use at most the slow lane plus
  one passing lane (`maxLanesFromSlowSide`); bicycles/pedestrians stay on
  the slow-side lane; pedestrians never change lanes.

Known simplifications vs LMRS: no socio-speed/queue/bus-stop incentives, no
urgency-vs-desire distinction, and the "second lane lane-changer" term of
OTS gap acceptance is not implemented. Lane bookkeeping uses edge-at-½
during the change (between OTS `START` and `EDGE`); OTS's `START_AND_EDGE`
low-speed variant is a candidate refinement.

## Vehicle classes

Presets (dimensions/max speeds follow OTS `DefaultsNl` constants where
they exist): car 4.19×1.7 m @180 km/h, truck 12×2.55 @90 (OTS uses a
Normal(90, 2.5) distribution; RDTE uses a constant plus type limit),
bus 12×2.55 @100, motorcycle 2.1×0.7 @180, bicycle 1.9×0.6 @35.
Kombi (5.8×2.0 @140) and pedestrian (0.5×0.5 @6 km/h) are RDTE presets:
`DefaultsNl` defines **no** pedestrian template (see audit matrix B2).
Acceleration capability bounds and per-class behaviour tweaks are RDTE
presets (documented in `driver_params.hpp`), not OTS values.
Pedestrians and bicycles use the same following machinery with their own
parameters on footpath/bicycle lanes. Buses/kombis serve `StopArea`s by
stopping at the stop line via the car-following stop logic and dwelling
for the configured time before departing (once per stop per vehicle).
