#pragma once
#include "driver_params.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <span>

namespace rdte {

// ---- Speed limits (mirrors OTS SpeedLimit / SpeedLimits records) ----
struct SpeedLimitInfo {
    Speed speed{};
    bool enforced = false;
    bool present = false;
};
struct SpeedLimits {
    SpeedLimitInfo lane{};
    SpeedLimitInfo gtuType{};
};

// Observed leader for car-following. distance = net gap (ego front bumper to
// leader rear bumper) along the perceived path; must be > 0 for the models
// below (callers guarantee; a non-positive first gap yields -inf, as in OTS).
struct LeaderObs {
    double distance = 0.0; // m, net gap
    Speed speed{};
    Length length{0.0};
    uint64_t id = 0;
};

enum class CarFollowingKind { Idm, IdmPlus, IdmPlusMulti };
enum class RelaxationKind { Dynamic, Lmrs, Static };
enum class GapAcceptanceKind { Informed, Relaxed };

struct CarFollowingConfig {
    CarFollowingKind kind = CarFollowingKind::IdmPlus;
    RelaxationKind relaxation = RelaxationKind::Dynamic;
    GapAcceptanceKind gapAcceptance = GapAcceptanceKind::Relaxed;
    int nLeaders = 2;       // for IdmPlusMulti
    double defaultNoLimitSpeedKmh = 130.0; // OTS NO_SPEED_LIMIT_SPEED
};

// OTS AbstractIdm.IdmDesiredSpeedModel: min of lane and GTU-type limits
// (factor capped at 1.0 when enforced), else fSpeed * 130 km/h; always
// capped by max vehicle speed.
inline Speed desiredSpeedFromLimits(const DriverParams& p, const SpeedLimits& limits, Speed maxVehicleSpeed,
                                    double noLimitKmh = 130.0) {
    std::optional<Speed> speed;
    if (limits.lane.present) {
        double f = p.fSpeed;
        if (limits.lane.enforced && f > 1.0) f = 1.0;
        speed = limits.lane.speed * f;
    }
    if (limits.gtuType.present) {
        double f = p.fSpeedGtu;
        if (limits.gtuType.enforced && f > 1.0) f = 1.0;
        Speed s = limits.gtuType.speed * f;
        speed = speed ? minSpeed(*speed, s) : s;
    }
    // NOTE (documented deviation from OTS AbstractIdm as written): OTS falls
    // through to the no-limit default when a GTU-type limit is present, which
    // ignores the lane limit (masked in OTS defaults because maxVehicleSpeed
    // equals the type limit for trucks). RDTE uses the intended semantics:
    // the minimum of all applicable limits, capped by max vehicle speed.
    if (speed) {
        return minSpeed(maxVehicleSpeed, *speed);
    }
    return minSpeed(maxVehicleSpeed, Speed::kmh(noLimitKmh) * p.fSpeed);
}

// OTS IdmDesiredHeadwayModel: s0 + v*T (using the *effective* T, which may
// have been relaxed).
inline Length desiredHeadway(const DriverParams& p, Speed speed, Duration effectiveT) {
    return Length{p.s0.si() + speed.si() * effectiveT.si()};
}

// OTS AbstractIdm.dynamicHeadwayTerm (with kappa relaxation of dv sensitivity).
inline double dynamicHeadwayTerm(const DriverParams& p, Speed ego, Speed leader, double kappa) {
    double dv = ego.si() - leader.si();
    double v2 = dv < 0.0 ? ego.si() : (1.0 - kappa) * ego.si() + kappa * dv;
    return v2 * dv / (2.0 * std::sqrt(p.a.si() * p.b.si()));
}
// OTS AbstractIdm.dynamicDesiredHeadway: max(s0, s0dyn) where s* floored at s0.
inline double dynamicDesiredHeadway(const DriverParams& p, Speed ego, Length desiredHeadwayLen, Speed leader,
                                    double kappa, Duration effectiveTdummy = {}) {
    (void)effectiveTdummy;
    double sStar = desiredHeadwayLen.si() + dynamicHeadwayTerm(p, ego, leader, kappa);
    return std::max(sStar, p.s0.si());
}

// Effective (T,kappa) used by car following given an agent's relaxation state.
struct RelaxationState {
    double kappa = 0.0;          // current kappa (Dynamic)
    Duration T{1.2};             // current T (Dynamic/Lmrs/Static claimed value)
    bool initialized = false;
    uint64_t leaderId = 0;
};

// OTS Relaxation.DYNAMIC.requiredRelaxationLevel, transcribed faithfully.
// Returns unbounded level: <=0 no relaxation needed, >1 (incl. +inf) unsafe.
inline double requiredRelaxationLevel(const DriverParams& p, Speed followerSpeed, double distanceToLeader,
                                      Speed leaderSpeed, Acceleration b) {
    double s0 = p.s0.si();
    if (distanceToLeader < s0) return std::numeric_limits<double>::infinity();
    double tMax = p.Tmax.si();
    double v = followerSpeed.si();
    double dv = v - leaderSpeed.si();
    double b2 = 2.0 * b.si();
    double sk0 = v * tMax + v * dv / b2;
    double sk1 = (dv < 0.0 ? v : dv) * dv / b2;
    double possible = sk0 - sk1;
    if (possible > 0.0) return (s0 + sk0 - distanceToLeader) / possible;
    return (s0 + sk0 <= distanceToLeader) ? 0.0 : std::numeric_limits<double>::infinity();
}
inline bool isSafeGap(const DriverParams& p, Speed followerSpeed, double leaderDistance, Speed leaderSpeed,
                      double relaxation) {
    double k = std::clamp(relaxation, 0.0, 1.0);
    return requiredRelaxationLevel(p, followerSpeed, leaderDistance, leaderSpeed, p.b) <= k;
}

// Interpolation of T under headway relaxation kinds (OTS HeadwayRelaxation).
inline Duration interpolatedHeadway(const DriverParams& p, RelaxationKind kind, double relaxation) {
    double rel = std::clamp(relaxation, 0.0, 1.0);
    if (kind == RelaxationKind::Lmrs) {
        return Duration{rel * p.Tmin.si() + (1.0 - rel) * p.Tmax.si()};
    }
    // Dynamic setRelaxation and Static both use (1-rel)*Tmax for T.
    return Duration{(1.0 - rel) * p.Tmax.si()};
}

// IDM free term, limited below by -b0 (OTS AbstractIdm.followingAcceleration).
inline Acceleration idmFreeTerm(const DriverParams& p, Speed speed, Speed desired) {
    // Zero desired speed (e.g. a held/stopped vehicle): remain stopped, or
    // decelerate gently to a stop if moving. (Limit of the IDM free term.)
    if (desired.si() <= 1e-9) {
        return Acceleration{speed.si() <= 1e-12 ? 0.0 : -p.b0.si()};
    }
    double aFree = p.a.si() * (1.0 - std::pow(speed.si() / desired.si(), p.delta));
    aFree = std::max(aFree, -p.b0.si());
    return Acceleration{aFree};
}

// Full following acceleration with explicit desired speed/headway and leaders
// sorted closest-first. Effective T/kappa passed in (relaxation applied by caller).
inline Acceleration followingAccelerationEx(const DriverParams& p, Speed speed, Speed desiredSpeed,
                                            Duration effectiveT, double kappa,
                                            std::span<const LeaderObs> leaders, const CarFollowingConfig& cfg) {
    if (!leaders.empty() && leaders[0].distance <= 0.0) {
        return Acceleration{-std::numeric_limits<double>::infinity()};
    }
    Acceleration aFree = idmFreeTerm(p, speed, desiredSpeed);
    if (leaders.empty()) return aFree;
    Length desiredHeadwayLen = desiredHeadway(p, speed, effectiveT);
    const LeaderObs& leader = leaders[0];
    if (cfg.kind == CarFollowingKind::IdmPlusMulti) {
        double aIntMulti = std::numeric_limits<double>::infinity();
        double cumulLengths = 0.0;
        int n = std::max(1, cfg.nLeaders);
        for (std::size_t i = 0; i < leaders.size() && static_cast<int>(i) < n; ++i) {
            double mult = static_cast<double>(i + 1);
            Length dh{desiredHeadwayLen.si() * mult};
            double effDist = leaders[i].distance - cumulLengths;
            if (effDist <= 0) { aIntMulti = -std::numeric_limits<double>::infinity(); break; }
            double sRatio = dynamicDesiredHeadway(p, speed, dh, leaders[i].speed, kappa) / effDist;
            double aInt = p.a.si() * (1.0 - sRatio * sRatio);
            aIntMulti = std::min(aIntMulti, aInt);
            cumulLengths += leaders[i].length.si();
        }
        return Acceleration{aIntMulti < aFree.si() ? aIntMulti : aFree.si()};
    }
    double sRatio = dynamicDesiredHeadway(p, speed, desiredHeadwayLen, leader.speed, kappa) / leader.distance;
    if (cfg.kind == CarFollowingKind::Idm) {
        return Acceleration{aFree.si() - p.a.si() * sRatio * sRatio};
    }
    // IdmPlus
    double aInt = p.a.si() * (1.0 - sRatio * sRatio);
    return Acceleration{aInt < aFree.si() ? aInt : aFree.si()};
}

// Convenience: following acceleration deriving desired speed/headway from limits
// and the agent's relaxation state.
inline Acceleration followingAcceleration(const DriverParams& p, Speed speed, const SpeedLimits& limits,
                                          Speed maxVehicleSpeed, std::span<const LeaderObs> leaders,
                                          const RelaxationState& rel, const CarFollowingConfig& cfg) {
    Speed desired = desiredSpeedFromLimits(p, limits, maxVehicleSpeed, cfg.defaultNoLimitSpeedKmh);
    double kappa = (cfg.relaxation == RelaxationKind::Dynamic) ? rel.kappa : p.kappa;
    Duration effT = rel.initialized ? rel.T : p.T;
    // For Lmrs/Static modes the claimed T is rel.T as well (set on init/relax).
    return followingAccelerationEx(p, speed, desired, effT, kappa, leaders, cfg);
}
inline Acceleration followSingleLeader(const DriverParams& p, Speed speed, const SpeedLimits& limits,
                                       Speed maxVehicleSpeed, double distance, Speed leaderSpeed,
                                       const RelaxationState& rel, const CarFollowingConfig& cfg) {
    LeaderObs lead{distance, leaderSpeed, Length{0}, 0};
    std::span<const LeaderObs> span{&lead, 1};
    return followingAcceleration(p, speed, limits, maxVehicleSpeed, span, rel, cfg);
}
// Relaxation state transitions (OTS Relaxation.DYNAMIC / HeadwayRelaxation).
// initDynamicRelaxation: k = max(kCur, min(kReq, 1)); claimed T=(1-k)*Tmax, kappa=k.
inline RelaxationState initDynamicRelaxation(const RelaxationState& cur, const DriverParams& p, Speed egoSpeed,
                                             double leaderDistance, Speed leaderSpeed) {
    RelaxationState rel = cur;
    double kReq = requiredRelaxationLevel(p, egoSpeed, leaderDistance, leaderSpeed, p.b);
    rel.kappa = std::clamp(std::max(cur.kappa, std::min(kReq, 1.0)), 0.0, 1.0);
    rel.T = Duration{(1.0 - rel.kappa) * p.Tmax.si()};
    rel.initialized = true;
    return rel;
}
// HeadwayRelaxation init: claimed T interpolated from the supplied lane-change
// desire (leader DLC on NEW_LEADER, ego DLC on EGO_LANE_CHANGE in OTS).
inline RelaxationState initHeadwayRelaxation(const RelaxationState& cur, const DriverParams& p, RelaxationKind kind,
                                             double desire) {
    RelaxationState rel = cur;
    rel.T = interpolatedHeadway(p, kind, desire);
    rel.kappa = p.kappa;
    rel.initialized = true;
    return rel;
}
// One relax() step (OTS Relaxation.*.relax): Dynamic decays claimed kappa by
// (1-dt/tau) and moves T toward Tmax with ratio min(dt/tau,1); headway kinds
// move T toward Tmax the same way. Caller decides *when* this runs (OTS: not
// on steps where a lane change is initiated/continued).
inline void relaxStep(RelaxationState& rel, const DriverParams& p, RelaxationKind kind, double dt) {
    double ratio = std::min(1.0, dt / p.tau.si());
    if (kind == RelaxationKind::Dynamic) {
        rel.kappa = (1.0 - ratio) * rel.kappa;
    }
    rel.T = Duration{(1.0 - ratio) * rel.T.si() + ratio * p.Tmax.si()};
}

// Synchronization acceleration (OTS LmrsUtil.synchronizationAcceleration):
// setRelaxation overrides T only; the claimed kappa is left in effect
// (Relaxation.DYNAMIC.setRelaxation touches only ParameterTypes.T). Pass the
// follower's claimed kappa (agent relaxation kappa under Dynamic, else the
// base DriverParams kappa); claimedKappa < 0 selects the base param kappa.
inline Acceleration synchronizationAcceleration(const DriverParams& p, Speed speed, const SpeedLimits& limits,
                                                Speed maxVehicleSpeed, double distance, Speed leaderSpeed,
                                                double relaxation, const CarFollowingConfig& cfg,
                                                double claimedKappa = -1.0) {
    Duration tRel = interpolatedHeadway(p, cfg.relaxation, relaxation);
    double kappa = claimedKappa >= 0.0 ? claimedKappa : p.kappa;
    Speed desired = desiredSpeedFromLimits(p, limits, maxVehicleSpeed, cfg.defaultNoLimitSpeedKmh);
    LeaderObs lead{distance, leaderSpeed, Length{0}, 0};
    std::span<const LeaderObs> span{&lead, 1};
    // Use single-leader IDM+ semantics regardless of multi-leader setting.
    CarFollowingConfig single = cfg;
    if (single.kind == CarFollowingKind::IdmPlusMulti) single.kind = CarFollowingKind::IdmPlus;
    return followingAccelerationEx(p, speed, desired, tRel, kappa, span, single);
}
// Stop at a stationary object at net distance (OTS CarFollowingUtil.stop).
inline Acceleration stopAcceleration(const DriverParams& p, Speed speed, const SpeedLimits& limits,
                                     Speed maxVehicleSpeed, double distance, const RelaxationState& rel,
                                     const CarFollowingConfig& cfg) {
    return followSingleLeader(p, speed, limits, maxVehicleSpeed, distance, Speed{0}, rel, cfg);
}
// OTS CarFollowingUtil.approachTargetSpeed: virtual vehicle at targetSpeed^2/v
// placed one equilibrium headway beyond the location.
inline Acceleration approachTargetSpeed(const DriverParams& p, Speed speed, const SpeedLimits& limits,
                                        Speed maxVehicleSpeed, double distance, Speed targetSpeed,
                                        const RelaxationState& rel, const CarFollowingConfig& cfg) {
    if (distance < 0 || targetSpeed.si() < 0) return Acceleration{0};
    Speed virtualSpeed = speed.si() > 0 ? Speed{targetSpeed.si() * targetSpeed.si() / speed.si()}
                                        : Speed{std::numeric_limits<double>::max()};
    Duration effT = rel.initialized ? rel.T : p.T;
    Length headwayAtVirtual = desiredHeadway(p, virtualSpeed, effT);
    double virtualDistance = distance + headwayAtVirtual.si();
    LeaderObs lead{virtualDistance, virtualSpeed, Length{0}, 0};
    std::span<const LeaderObs> span{&lead, 1};
    Speed desired = desiredSpeedFromLimits(p, limits, maxVehicleSpeed, cfg.defaultNoLimitSpeedKmh);
    double kappa = (cfg.relaxation == RelaxationKind::Dynamic) ? rel.kappa : p.kappa;
    return followingAccelerationEx(p, speed, desired, effT, kappa, span, cfg);
}
// OTS constantAccelerationStop: -0.5 v^2 / (distance - s0)
inline Acceleration constantAccelerationStop(const DriverParams& p, Speed speed, double distance) {
    double denom = distance - p.s0.si();
    if (denom <= 1e-9) return Acceleration{-std::numeric_limits<double>::infinity()};
    return Acceleration{-0.5 * speed.si() * speed.si() / denom};
}

// Bounded by vehicle capability (OTS VehicleModel.MINMAX).
inline Acceleration boundAcceleration(Acceleration a, Acceleration maxAccel, Acceleration minAccel) {
    if (a.si() > maxAccel.si()) return maxAccel;
    if (a.si() < minAccel.si()) return minAccel;
    return a;
}
// ---- Desire/Urgency aggregation (OTS LmrsUtil.getLaneChangeUrgency) ----
// Mandatory incentives (in RDTE: route) combine by maximum; voluntary
// incentives (speed, stay-on-slow) sum. The aggregated desire per side is
//   desire = mandatory + lambdaV * thetaV(mandatory, voluntary) * voluntary
// where thetaV is 1 when |mandatory| <= dSync or when mandatory and
// voluntary agree in sign, and decreases linearly from 1 to 0 across
// dSync..dCoop for opposing signs (OTS getThetaV). Urgency per side is the
// mandatory desire itself (OTS Urgency record), used by synchronization /
// cooperation floors: decel from courtesy or sync is limited to
// -urgency * bUrg with bUrg = b when urgency >= dCoop else b0 (OTS
// Cooperation.PASSIVE / Synchronization).
struct DesireUrgency {
    double desireLeft = 0.0;
    double desireRight = 0.0;
    double urgencyLeft = 0.0;
    double urgencyRight = 0.0;
};
inline double thetaV(double mandatory, double voluntary, double dSync, double dCoop) {
    double a = std::fabs(mandatory);
    if (a <= dSync || mandatory * voluntary >= 0.0) return 1.0;
    if (a < dCoop) return (dCoop - a) / std::max(1e-12, dCoop - dSync);
    return 0.0;
}
inline DesireUrgency aggregateDesires(double mandatoryLeft, double mandatoryRight, double voluntaryLeft,
                                      double voluntaryRight, const DriverParams& p) {
    DesireUrgency out;
    out.desireLeft = mandatoryLeft + p.lambdaV * thetaV(mandatoryLeft, voluntaryLeft, p.dSync, p.dCoop) * voluntaryLeft;
    out.desireRight = mandatoryRight + p.lambdaV * thetaV(mandatoryRight, voluntaryRight, p.dSync, p.dCoop) * voluntaryRight;
    // OTS Urgency record clamp: urgency in [0, desire] if desire > 0, else 0.
    auto clampUrgency = [](double desire, double mandatory) {
        return desire < 0.0 ? 0.0 : std::clamp(mandatory, 0.0, desire);
    };
    out.urgencyLeft = clampUrgency(out.desireLeft, mandatoryLeft);
    out.urgencyRight = clampUrgency(out.desireRight, mandatoryRight);
    return out;
}
// OTS urgency decel floor: courtesy/sync braking magnitude is capped at
// urgency * bUrg (bUrg = b if urgency >= dCoop else b0). Returns the floor
// acceleration (negative or zero) that bounds a courtesy/sync acceleration.
inline double urgencyDecelFloor(double urgency, const DriverParams& p) {
    double bUrg = (urgency >= p.dCoop) ? p.b.si() : p.b0.si();
    return -std::clamp(urgency, 0.0, 1.0) * bUrg;
}

// OTS VehicleModel default braking-light rule.
inline bool brakingLightsOn(Speed speed, Acceleration a) {
    double threshold = (speed.si() < 6.9444444 ? 0.0 : -0.2) - 0.15 - 0.00025 * speed.si() * speed.si();
    return a.si() < threshold;
}

} // namespace rdte
