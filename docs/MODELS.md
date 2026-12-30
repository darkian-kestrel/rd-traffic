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
  relaxed T). The claimed κ is kept in synchronization (OTS
  `LmrsUtil.synchronizationAcceleration` overrides T only); pinned by exact
  analytic tests at κ=0 and κ=1 (audit E5, fixed in M1). The
  second-lane-changer term is implemented in both modes (M2 test scenario).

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
  lane changer with desire ≥ `dCoop` whose rear is ahead of them, gated to
  speeds ≥ creep speed 9 km/h (OTS `Cooperation.PASSIVE_MOVING`, the OTS
  default) and floored at `−u_eff·bUrg` (OTS urgency decel floor,
  `bUrg = b` if urgency ≥ `dCoop` else `b0`). Documented RDTE deviation:
  `u_eff = max(mandatory urgency, directional desire)` so voluntary
  changers — whose OTS urgency is 0, which would disable the floor
  entirely — still receive bounded cooperation at game fidelity.

The result is bounded by vehicle capability (`maxAcceleration`/
`minAcceleration`). Note (audit finding): OTS `VehicleModel.MINMAX`
exists but has no call site in OTS's LMRS flow (effective OTS bound is
only a −100 m/s² plan clamp), so RDTE's always-bound behaviour is a
deliberate game-engine deviation, not OTS-effective semantics — see
audit matrix B3. The braking-light empirical rule (`brakingLightsOn`) is
wired into agent state (`Agent::brakingLights`, updated every step from
the decided acceleration) and exported through the C ABI.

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

Desire/Urgency aggregation (M2, OTS `LmrsUtil.getLaneChangeUrgency`):
mandatory desire (route, combined by maximum) and voluntary desire (speed +
stay-on-slow, summed) combine per side as
`desire = mandatory + lambdaV · thetaV · voluntary`, where `thetaV` is 1
unless mandatory and voluntary oppose in sign, then falls linearly from 1
to 0 across `dSync..dCoop` (actor `lambdaV`, default 1.0). Urgency per side
is the mandatory desire clamped to `[0, desire]` (OTS `Urgency` record) and
feeds the courtesy/sync decel floors above. Cancellation: a pre-edge lane
change is cancelled when the directional desire drops below `dFree`
(OTS replan-to-NONE semantics), in addition to the alongside/gap vetoes.
Initiation additionally rejects manoeuvres while infrastructure braking
exceeds `bCrit` on the current lane, when a red light on the target lane
cannot be stopped for within `bCrit`, or when a vehicle occupies a merge
conflict <10 m ahead on the target lane (OTS `acceptLaneChange` F14 checks,
at RDTE snapshot fidelity). Lane bookkeeping is EDGE-at-½ with the OTS
`START_AND_EDGE` low-speed variant: below 5 km/h the booking switches at
START (immediately), which avoids the dense-traffic crawl deadlock.

Perception (M2): leader search is branch-aware at genuine forks — when a
downstream lane (not the ego's booked lane) splits into successor lanes
that do not conflict with each other, leaders on every branch are
considered, closest first; junction connector sets always conflict
pairwise and therefore keep single-path (route/straightest) perception, so
signalised-junction behaviour is unchanged. Neighbour-lane longitudinal
positions (follower/alongside/booking transfer) use true geometric
projection (`Polyline::projectS`), not arc-length scaling.

Known simplifications vs full LMRS: the 18-class incentive library is
reduced to route/speed/stay-on-slow (socio-speed, queue, bus-stop and
courtesy-at-desire-level incentives remain omitted — audit F7–F11);
voluntary-changer courtesy uses the documented `u_eff` deviation above.

## Demand, distributions and public transport (M4)

- Typed samplers on per-stream `Rng`: Normal, truncated Normal, LogNormal,
  Triangular, Uniform, Exponential, discrete-weighted (moment-tested).
- Generators support exponential/constant/uniform/triangular/lognormal
  headways and per-spawn normal variation of maximum speed (mirrors OTS
  template distributions such as truck Normal(90, 2.5) km/h).
- OD demand (`OdCell`): per-cell exponential departures on the cell's own
  RNG stream (effective mean = meanHeadway/rateWeight), route computed by
  Dijkstra at spawn; unreachable destinations fail explicitly and count in
  stats — never a silent wrong-direction spawn.
- Scheduled PT (`PtSchedule`, decision D7 = yes): deterministic timetable
  departures (`firstDeparture + k·headway`) serving `StopArea` dwells along
  the route; blocked entries are retried next step (delayed, counted in
  `missedAttempts`), never dropped.

## Vehicle classes

Presets (dimensions/max speeds follow OTS `DefaultsNl` constants where
they exist): car 4.19×1.7 m @180 km/h, truck 12×2.55 @90 (OTS uses a
Normal(90, 2.5) distribution; RDTE uses a constant plus type limit),
bus 12×2.55 @100, motorcycle 2.1×0.7 @180, bicycle 1.9×0.6 @35.
Van (5.0×2.4 @180), Emergency (5.0×2.55 @180) and Moped (inherits the
bicycle template 1.9×0.6 @35, motorised bounds are RDTE presets) follow OTS
`DefaultsNl` templates (M4). Kombi (5.8×2.0 @140) and pedestrian
(0.5×0.5 @6 km/h) are RDTE presets: `DefaultsNl` defines **no** pedestrian
template (see audit matrix B2).
Acceleration capability bounds and per-class behaviour tweaks are RDTE
presets (documented in `driver_params.hpp`), not OTS values.
Pedestrians and bicycles use the same following machinery with their own
parameters on footpath/bicycle lanes. Buses/kombis serve `StopArea`s by
stopping at the stop line via the car-following stop logic and dwelling
for the configured time before departing (once per stop per vehicle).
