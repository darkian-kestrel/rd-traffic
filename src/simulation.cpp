#include "rdte/simulation.hpp"
#include "rdte/routing.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace rdte {
namespace {
double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }
double smoothstep(double t) {
    t = clamp01(t);
    return t * t * (3.0 - 2.0 * t);
}
// Next inter-departure headway from a generator's own stream, per its
// configured distribution. Floored at 0.01 s to keep departures well-formed.
double drawHeadway(Generator& gen) {
    double h = gen.meanHeadwaySec;
    switch (gen.headwayKind) {
        case HeadwayDistribution::Exponential:
            h = gen.rng.exponential(std::max(0.01, gen.meanHeadwaySec));
            break;
        case HeadwayDistribution::Constant:
            h = gen.meanHeadwaySec;
            break;
        case HeadwayDistribution::Uniform:
            h = gen.rng.uniform(gen.headwayMinSec, gen.headwayMaxSec);
            break;
        case HeadwayDistribution::Triangular:
            h = gen.rng.triangular(gen.headwayMinSec, gen.meanHeadwaySec, gen.headwayMaxSec);
            break;
        case HeadwayDistribution::LogNormal: {
            double mu = std::log(std::max(0.01, gen.meanHeadwaySec));
            h = gen.rng.logNormal(mu, std::max(0.0, gen.headwaySigma));
            break;
        }
    }
    return std::max(0.01, h);
}
} // namespace

Simulation::Simulation(Network network, SimulationConfig config, uint64_t seed)
    : network_(std::move(network)), config_(config), seed_(seed) {
    if (config_.dt <= 0) config_.dt = 0.5;
}

#ifndef RDTE_VERSION_STR
#define RDTE_VERSION_STR "0.1.0"
#endif
const char* Simulation::version() const { return RDTE_VERSION_STR; }

SpeedLimits Simulation::speedLimitsFor(const Agent& agent, LaneId laneId) const {
    SpeedLimits limits;
    if (auto* lane = network_.lane(laneId)) {
        auto it = lane->speedLimitsByClass.find(agent.cls());
        if (it != lane->speedLimitsByClass.end()) {
            limits.lane = SpeedLimitInfo{it->second, lane->speedLimitEnforced, true};
        } else if (lane->speedLimit) {
            limits.lane = SpeedLimitInfo{*lane->speedLimit, lane->speedLimitEnforced, true};
        }
    }
    if (agent.characteristics.typeSpeedLimit) {
        limits.gtuType = SpeedLimitInfo{*agent.characteristics.typeSpeedLimit, false, true};
    }
    return limits;
}

Speed Simulation::desiredSpeedInLane(const Agent& agent, LaneId laneId) const {
    Speed d = desiredSpeedFromLimits(agent.characteristics.params, speedLimitsFor(agent, laneId),
                                     agent.characteristics.maxSpeed, config_.following.defaultNoLimitSpeedKmh);
    if (agent.desiredSpeedOverride) d = minSpeed(d, *agent.desiredSpeedOverride);
    return d;
}

int Simulation::routePositionOf(const Agent& agent, LaneId lane) const {
    if (agent.route.empty()) return -1;
    std::size_t start = std::min(agent.routeIndex, agent.route.size());
    for (std::size_t i = start; i < agent.route.size(); ++i)
        if (agent.route[i] == lane) return static_cast<int>(i);
    for (std::size_t i = 0; i < agent.route.size(); ++i)
        if (agent.route[i] == lane) return static_cast<int>(i);
    return -1;
}

LaneId Simulation::straightestSuccessor(LaneId fromLane, GtuClass cls) const {
    auto* from = network_.lane(fromLane);
    if (!from) return kNoLane;
    LaneId best = kNoLane;
    double bestScore = std::numeric_limits<double>::infinity();
    double hFrom = from->headingAt(from->length);
    Vec2 pFrom = from->endPoint();
    for (auto cand : from->successors) {
        auto* l = network_.lane(cand);
        if (!l || !l->allows(cls)) continue;
        double dh = std::fabs(angleDifference(l->headingAt(0.0), hFrom));
        double gap = (l->startPoint() - pFrom).length();
        double score = dh * 100.0 + gap;
        if (score < bestScore - 1e-12) { bestScore = score; best = cand; }
    }
    return best;
}

LaneId Simulation::navigationSuccessor(const Agent& agent, LaneId fromLane) const {
    auto* from = network_.lane(fromLane);
    if (!from) return kNoLane;
    int rp = routePositionOf(agent, fromLane);
    if (rp >= 0 && rp + 1 < static_cast<int>(agent.route.size())) {
        for (std::size_t j = static_cast<std::size_t>(rp + 1); j < agent.route.size(); ++j) {
            LaneId nxt = agent.route[j];
            if (std::find(from->successors.begin(), from->successors.end(), nxt) != from->successors.end()) {
                auto* nl = network_.lane(nxt);
                if (nl && nl->allows(agent.cls())) return nxt;
            }
        }
    }
    return straightestSuccessor(fromLane, agent.cls());
}

std::optional<uint64_t> Simulation::addAgent(const AgentSpec& spec) {
    auto* lane = network_.lane(spec.lane);
    if (!lane) return std::nullopt;
    if (!lane->allows(spec.characteristics.cls)) return std::nullopt;
    if (spec.characteristics.validate()) return std::nullopt;
    if (spec.s < 0 || spec.s > lane->length) return std::nullopt;
    double rear = spec.s - spec.characteristics.length.si();
    double front = spec.s;
    for (auto& a : agents_) {
        if (a.finished || a.lane != spec.lane) continue;
        double ar = a.rearS(), af = a.frontS();
        if (front > ar + 1e-9 && rear < af - 1e-9) return std::nullopt; // overlap
    }
    Agent agent;
    agent.id = nextAgentId_++;
    agent.externalId = spec.externalId;
    agent.characteristics = spec.characteristics;
    agent.lane = spec.lane;
    agent.s = spec.s;
    agent.speed = spec.speed.si() < 0 ? Speed{0} : spec.speed;
    agent.route = spec.route;
    agent.destinationLane = spec.destinationLane;
    int rp = routePositionOf(agent, spec.lane);
    agent.routeIndex = rp >= 0 ? static_cast<std::size_t>(rp) : 0;
    agent.desiredSpeedOverride = spec.desiredSpeedOverride;
    agent.spawnTime = time_;
    agent.relaxation.T = spec.characteristics.params.T;
    agent.relaxation.kappa = spec.characteristics.params.kappa;
    agent.relaxation.initialized = false;
    agents_.push_back(std::move(agent));
    stats_.spawned++;
    return agents_.back().id;
}

int Simulation::addGenerator(Generator gen) {
    gen.rngStreamId = nextGeneratorStream_++;
    gen.rng.reseed(seed_, gen.rngStreamId);
    gen.nextDepartureTime = time_ + drawHeadway(gen);
    generators_.push_back(std::move(gen));
    return static_cast<int>(generators_.size() - 1);
}

int Simulation::addOdDemand(OdCell cell) {
    OdDemandState st;
    st.cell = std::move(cell);
    st.rngStreamId = nextOdStream_++;
    st.rng.reseed(seed_, st.rngStreamId);
    double w = std::max(1e-6, st.cell.rateWeight);
    double mean = std::max(0.01, st.cell.meanHeadwaySec) / w;
    st.nextDepartureTime = time_ + st.rng.exponential(mean);
    odDemands_.push_back(std::move(st));
    return static_cast<int>(odDemands_.size() - 1);
}

int Simulation::addPtSchedule(PtSchedule schedule) {
    schedule.nextDepartureTime = schedule.firstDepartureTime;
    if (schedule.nextDepartureTime < time_) {
        // Advance to the first slot at/after now (timetable kept, past slots skipped).
        if (schedule.headwaySec > 0) {
            double k = std::ceil((time_ - schedule.nextDepartureTime) / schedule.headwaySec);
            schedule.nextDepartureTime += k * schedule.headwaySec;
        } else {
            schedule.nextDepartureTime = time_;
        }
    }
    ptSchedules_.push_back(std::move(schedule));
    return static_cast<int>(ptSchedules_.size() - 1);
}

Simulation::RegionStats Simulation::regionStats(LaneId laneId, double s0, double s1) const {
    RegionStats rs;
    rs.segmentLengthM = std::max(0.0, s1 - s0);
    double sumSpeed = 0.0;
    for (const auto& a : agents_) {
        if (a.finished || a.lane != laneId) continue;
        double rear = a.rearS();
        if (a.s > s0 && rear < s1) { // vehicle interval overlaps the segment
            rs.count++;
            sumSpeed += a.speed.si();
        }
    }
    rs.meanSpeedKmh = rs.count > 0 ? (sumSpeed / static_cast<double>(rs.count)) * 3.6 : 0.0;
    rs.densityPerKm = rs.segmentLengthM > 0 ? static_cast<double>(rs.count) / rs.segmentLengthM * 1000.0 : 0.0;
    return rs;
}

double Simulation::agentHeading(const Agent& agent) const {
    double centre = agent.s - agent.characteristics.length.si() * 0.5;
    auto headingOn = [&](LaneId laneId, double frontS) {
        auto* lane = network_.lane(laneId);
        if (!lane) return 0.0;
        double c = std::clamp(frontS - agent.characteristics.length.si() * 0.5, 0.0, lane->length);
        return lane->headingAt(c);
    };
    (void)centre;
    double h = headingOn(agent.lane, agent.s);
    if (agent.changingLane && agent.laneChangeTarget != kNoLane) {
        LaneId origin = agent.laneChangeOrigin != kNoLane ? agent.laneChangeOrigin : agent.lane;
        double hO = headingOn(origin, agent.s);
        double hT = headingOn(agent.laneChangeTarget, agent.s);
        double f = smoothstep(agent.laneChangeProgress);
        h = normalizedAngle(hO + angleDifference(hT, hO) * f).si();
    }
    return h;
}

double Simulation::agentHeading(uint64_t id) const {
    auto* a = findAgent(id);
    return a ? agentHeading(*a) : 0.0;
}

namespace {
// Shared entry-gap + spawn used by OD demand and scheduled PT (mirrors the
// generator entry rule: stopping-distance gap at spawn speed).
bool trySpawnAtEntry(Simulation& sim, const VehicleCharacteristics& base, LaneId lane, double spawnSpeedKmh,
                     const std::vector<LaneId>& route, std::optional<LaneId> dest) {
    auto* lanePtr = sim.network().lane(lane);
    if (!lanePtr) return false;
    double spawnV = Speed::kmh(spawnSpeedKmh).si();
    double bComfort = std::max(0.1, base.params.b.si());
    double reqGap = base.params.s0.si() + spawnV * spawnV / (2.0 * bComfort);
    // entryGapFree is a Simulation member; replicate its rule via addAgent
    // overlap rejection plus an explicit leader-distance scan here.
    double frontS = base.length.si();
    for (const auto& a : sim.agents()) {
        if (a.finished || a.lane != lane) continue;
        if (a.rearS() >= frontS - 1e-9 && a.rearS() - frontS < reqGap) return false;
        if (a.rearS() < frontS && a.frontS() > frontS - base.length.si() - reqGap) return false;
    }
    AgentSpec spec;
    spec.characteristics = base;
    spec.lane = lane;
    spec.s = frontS;
    spec.speed = Speed::kmh(spawnSpeedKmh);
    spec.route = route;
    spec.destinationLane = dest;
    return sim.addAgent(spec).has_value();
}
} // namespace

void Simulation::processOdDemand() {
    for (auto& od : odDemands_) {
        if (!od.active) continue;
        if (time_ < od.nextDepartureTime - 1e-12) continue;
        auto& cell = od.cell;
        auto route = findRoute(network_, cell.originLane, cell.destinationLane, cell.characteristics.cls);
        double w = std::max(1e-6, cell.rateWeight);
        double mean = std::max(0.01, cell.meanHeadwaySec) / w;
        if (route.empty()) {
            od.failedRoutes++;
            stats_.odFailedRoutes++;
            od.nextDepartureTime = time_ + od.rng.exponential(mean);
            continue;
        }
        VehicleCharacteristics chars = cell.characteristics;
        if (cell.maxSpeedStdKmh > 0) {
            double baseKmh = chars.maxSpeed.kmh();
            chars.maxSpeed = Speed::kmh(od.rng.truncatedNormal(baseKmh, cell.maxSpeedStdKmh, 1.0, 2.0 * baseKmh));
        }
        if (trySpawnAtEntry(*this, chars, cell.originLane, cell.spawnSpeedKmh, route, cell.destinationLane)) {
            od.spawned++;
            stats_.odSpawned++;
            od.nextDepartureTime = time_ + od.rng.exponential(mean);
        } else {
            od.blockedAttempts++;
            od.nextDepartureTime = time_ + config_.dt;
        }
    }
}

void Simulation::processPtSchedules() {
    for (auto& pt : ptSchedules_) {
        if (!pt.active) continue;
        if (time_ < pt.nextDepartureTime - 1e-12) continue;
        if (trySpawnAtEntry(*this, pt.characteristics, pt.lane, pt.spawnSpeedKmh, pt.route, pt.destinationLane)) {
            pt.departures++;
            stats_.scheduledDepartures++;
            double hw = std::max(0.01, pt.headwaySec);
            pt.nextDepartureTime += hw;
            while (pt.nextDepartureTime <= time_ + 1e-12) pt.nextDepartureTime += hw; // skip slots lost to delay
        } else {
            pt.missedAttempts++;
            stats_.scheduledMissedAttempts++;
            // Retry next step: departure delayed, never dropped (timetable slot kept).
        }
    }
}

int Simulation::addTrafficLight(TrafficLight light) {
    lights_.push_back(std::move(light));
    return static_cast<int>(lights_.size() - 1);
}
int Simulation::addStopArea(StopArea stop) {
    stops_.push_back(std::move(stop));
    return static_cast<int>(stops_.size() - 1);
}
int Simulation::addDetector(LaneId lane, double s, uint32_t allowedClasses) {
    Detector det;
    det.lane = lane;
    det.s = s;
    det.allowedClasses = allowedClasses;
    det.createdAtTime = time_;
    detectors_.push_back(det);
    return static_cast<int>(detectors_.size() - 1);
}
void Simulation::clearStatistics() { stats_ = SimulationStats{}; }
bool Simulation::setTrafficLightManualColor(int index, std::optional<TrafficLightColor> color) {
    if (index < 0 || index >= static_cast<int>(lights_.size())) return false;
    lights_[index].manualColor = color;
    return true;
}
TrafficLightColor Simulation::trafficLightColor(int index) const {
    if (index < 0 || index >= static_cast<int>(lights_.size())) return TrafficLightColor::Black;
    return lights_[index].colorAt(time_);
}

const Agent* Simulation::findAgent(uint64_t id) const {
    for (auto& a : agents_) if (a.id == id) return &a;
    return nullptr;
}

Vec2 Simulation::agentWorldPosition(const Agent& agent) const {
    auto centreOn = [&](LaneId laneId, double frontS, double len) {
        auto* lane = network_.lane(laneId);
        if (!lane) return Vec2{};
        double c = std::clamp(frontS - len * 0.5, 0.0, lane->length);
        return lane->pointAt(c);
    };
    double len = agent.characteristics.length.si();
    if (agent.changingLane && agent.laneChangeTarget != kNoLane) {
        LaneId origin = agent.laneChangeOrigin != kNoLane ? agent.laneChangeOrigin : agent.lane;
        Vec2 pOrigin = centreOn(origin, agent.s, len);
        auto* tLane = network_.lane(agent.laneChangeTarget);
        auto* oLane = network_.lane(origin);
        Vec2 pTarget = centreOn(agent.laneChangeTarget, agent.s, len);
        if (tLane && oLane && oLane->length > 0) {
            double mappedFront = tLane->centreline.projectS(pOrigin);
            pTarget = centreOn(agent.laneChangeTarget, mappedFront, len);
        }
        double f = smoothstep(agent.laneChangeProgress);
        return pOrigin + (pTarget - pOrigin) * f;
    }
    return centreOn(agent.lane, agent.s, len);
}
Vec2 Simulation::agentWorldPosition(uint64_t id) const {
    auto* a = findAgent(id);
    return a ? agentWorldPosition(*a) : Vec2{};
}

bool Simulation::entryGapFree(const VehicleCharacteristics& c, LaneId laneId, double frontS, double requiredGap) const {
    double rear = frontS - c.length.si();
    for (auto& a : agents_) {
        if (a.finished || a.lane != laneId) continue;
        // require requiredGap between spawned front and any agent ahead, and no overlap behind
        if (a.rearS() >= frontS - 1e-9) {
            if (a.rearS() - frontS < requiredGap) return false;
        } else if (a.frontS() > rear - requiredGap) {
            return false;
        }
    }
    return true;
}

void Simulation::processGenerators() {
    for (auto& gen : generators_) {
        if (!gen.active) continue;
        auto* lane = network_.lane(gen.lane);
        if (!lane) continue;
        if (time_ < gen.nextDepartureTime - 1e-12) continue;
        double frontS = gen.characteristics.length.si();
        // Entry gap must cover the stopping distance at spawn speed (with the
        // vehicle's comfortable deceleration), not just s0: spawning at speed
        // behind a stopped queue with only s0 clearance would overshoot into
        // the leader within one ballistic step.
        double spawnV = Speed::kmh(gen.spawnSpeedKmh).si();
        double bComfort = std::max(0.1, gen.characteristics.params.b.si());
        double reqGap = gen.characteristics.params.s0.si() + spawnV * spawnV / (2.0 * bComfort);
        if (!entryGapFree(gen.characteristics, gen.lane, frontS, reqGap)) {
            gen.blockedAttempts++;
            stats_.generatorBlockedAttempts++;
            gen.nextDepartureTime = time_ + config_.dt;
            continue;
        }
        AgentSpec spec;
        spec.characteristics = gen.characteristics;
        if (gen.maxSpeedStdKmh > 0) {
            double baseKmh = gen.characteristics.maxSpeed.kmh();
            double drawn = gen.rng.truncatedNormal(baseKmh, gen.maxSpeedStdKmh, 1.0, 2.0 * baseKmh);
            spec.characteristics.maxSpeed = Speed::kmh(drawn);
        }
        spec.lane = gen.lane;
        spec.s = frontS;
        spec.speed = Speed::kmh(gen.spawnSpeedKmh);
        spec.route = gen.route;
        spec.destinationLane = gen.destinationLane;
        if (addAgent(spec)) {
            gen.spawned++;
            gen.nextDepartureTime = time_ + drawHeadway(gen);
        } else {
            gen.blockedAttempts++;
            stats_.generatorBlockedAttempts++;
            gen.nextDepartureTime = time_ + config_.dt;
        }
    }
}

void Simulation::step() {
    const double dt = config_.dt;
    const int64_t stepIndex = stepCounter_;
    processGenerators();
    processOdDemand();
    processPtSchedules();

    const std::size_t nAgents = agents_.size();
    const std::size_t nLanes = network_.lanes().size();

    // --- snapshot (reused scratch buffers) ---
    snapScratch_.assign(nAgents, Snapshot{});
    auto& snap = snapScratch_;
    if (occScratch_.size() != nLanes) occScratch_.assign(nLanes, {});
    auto& occ = occScratch_;
    for (auto& list : occ) list.clear();
    for (std::size_t i = 0; i < nAgents; ++i) {
        const Agent& a = agents_[i];
        snap[i] = Snapshot{a.id, a.lane, a.s, a.speed, a.characteristics.length, a.cls(),
                           a.changingLane, a.laneChangeTarget, a.laneChangeOrigin,
                           a.laneChangeDirection, a.laneChangeDesire, a.laneChangeProgress, a.desireLeft, a.desireRight,
                           a.urgencyLeft, a.urgencyRight};
        if (a.lane >= 0 && static_cast<std::size_t>(a.lane) < nLanes) occ[a.lane].push_back(static_cast<int>(i));
    }
    for (auto& list : occ) {
        std::sort(list.begin(), list.end(), [&](int x, int y) { return snap[x].s < snap[y].s; });
    }
    // conflicts per lane
    if (laneConflictsScratch_.size() != nLanes) laneConflictsScratch_.assign(nLanes, {});
    auto& laneConflicts = laneConflictsScratch_;
    for (auto& list : laneConflicts) list.clear();
    for (std::size_t ci = 0; ci < network_.conflicts().size(); ++ci) {
        auto& c = network_.conflicts()[ci];
        if (c.laneA >= 0 && static_cast<std::size_t>(c.laneA) < nLanes) laneConflicts[c.laneA].push_back(static_cast<int>(ci));
        if (c.laneB >= 0 && static_cast<std::size_t>(c.laneB) < nLanes && c.laneB != c.laneA)
            laneConflicts[c.laneB].push_back(static_cast<int>(ci));
    }
    // map lane -> lights (indices)
    if (laneLightsScratch_.size() != nLanes) laneLightsScratch_.assign(nLanes, {});
    auto& laneLights = laneLightsScratch_;
    for (auto& list : laneLights) list.clear();
    for (std::size_t li = 0; li < lights_.size(); ++li) {
        if (lights_[li].lane >= 0 && static_cast<std::size_t>(lights_[li].lane) < nLanes)
            laneLights[lights_[li].lane].push_back(static_cast<int>(li));
    }

    auto laneLen = [&](LaneId id) {
        auto* l = network_.lane(id);
        return l ? l->length : 0.0;
    };
    // Map a longitudinal position from one lane into a neighbouring lane by
    // projecting the world point onto the target centreline (true geometry),
    // rather than scaling by relative arc length (which distorts gaps when
    // parallel lanes have different lengths).
    auto mappedS = [&](LaneId from, double s, LaneId to) {
        auto* fromLane = network_.lane(from);
        auto* toLane = network_.lane(to);
        if (!fromLane || !toLane) return s;
        Vec2 p = fromLane->centreline.pointAt(std::clamp(s, 0.0, laneLen(from)));
        return toLane->centreline.projectS(p);
    };

    // Conflict lane pairs (for branch-leader gating below): lanes that cross
    // or merge with each other must not be treated as fork branches.
    std::set<std::pair<int, int>> conflictLanePairs;
    for (const auto& c : network_.conflicts()) {
        int a = std::min(c.laneA, c.laneB), b = std::max(c.laneA, c.laneB);
        if (a != b) conflictLanePairs.insert({a, b});
    }

    // Leader search: leaders along the navigation path starting at
    // (startLane, entryFrontS), branch-aware at forks (M2/G1). BFS over the
    // successor graph; at a lane with multiple successors the search follows
    // the route/straightest successor only, UNLESS the lane is not on the
    // ego route and the successor lanes do not conflict with each other
    // (a genuine fork/diverge, not a junction) — then leaders on every
    // branch are considered, closest first. Junction connectors always
    // conflict pairwise, so signalised-junction perception is unchanged.
    // entryFrontS is ego front in start-lane coordinates.
    auto leaderChain = [&](int egoIdx, LaneId startLane, double entryFrontS, double maxDist, int collect,
                           bool routeAware, std::vector<LeaderObs>& out) {
        out.clear();
        if (startLane < 0 || collect <= 0) return;
        const Agent& egoAgent = agents_[egoIdx];
        struct QItem { LaneId lane; double travelledToLaneStart; double entry; };
        QItem queue[256];
        int qHead = 0, qTail = 0;
        queue[qTail++] = QItem{startLane, -entryFrontS, entryFrontS};
        LaneId visited[128];
        int visitedCount = 0;
        while (qHead < qTail) {
            QItem item = queue[qHead++];
            LaneId cur = item.lane;
            bool seen = false;
            for (int vi = 0; vi < visitedCount; ++vi) if (visited[vi] == cur) seen = true;
            if (seen || visitedCount >= 128) continue;
            visited[visitedCount++] = cur;
            auto* lane = network_.lane(cur);
            if (!lane) continue;
            double entry = item.entry;
            double travelledToLaneStart = item.travelledToLaneStart;
            if (cur >= 0 && static_cast<std::size_t>(cur) < occ.size()) {
                const auto& occList = occ[cur];
                std::size_t startIdx = 0;
                if (entry > 0.0) {
                    std::size_t lo = 0, hi = occList.size();
                    while (lo < hi) {
                        std::size_t mid = (lo + hi) / 2;
                        if (snap[occList[mid]].s > entry - 1e-9) hi = mid; else lo = mid + 1;
                    }
                    startIdx = lo;
                }
                int takenHere = 0;
                for (std::size_t oi = startIdx; oi < occList.size() && takenHere < collect; ++oi) {
                    int idx = occList[oi];
                    if (idx == egoIdx) continue;
                    const Snapshot& o = snap[idx];
                    double rear = o.s - o.length.si();
                    if (!(o.s > entry - 1e-9)) continue;
                    double gap = travelledToLaneStart + rear;
                    bool dup = false;
                    for (auto& e : out) if (e.id == o.id) { dup = true; break; }
                    if (dup) continue;
                    out.push_back(LeaderObs{gap, o.speed, o.length, o.id});
                    takenHere++;
                }
                if (static_cast<int>(out.size()) >= 64) break;
            }
            double travelledToNext = travelledToLaneStart + lane->length;
            if (travelledToNext > maxDist) continue;
            // Successor selection.
            LaneId succ[16];
            int nSucc = 0;
            // Route-bound lanes follow the single route successor. A routeless
            // ego (or a lane not on its route) may explore fork branches.
            bool onRoute = routeAware && !egoAgent.route.empty() &&
                           (cur == egoAgent.lane || routePositionOf(egoAgent, cur) >= 0);
            if (onRoute) {
                LaneId next = navigationSuccessor(egoAgent, cur);
                if (next != kNoLane) succ[nSucc++] = next;
            } else {
                LaneId cand[16];
                int nCand = 0;
                for (auto s : lane->successors) {
                    auto* sl = network_.lane(s);
                    if (sl && sl->allows(egoAgent.cls()) && nCand < 16) cand[nCand++] = s;
                }
                bool branch = false;
                if (nCand > 1) {
                    branch = true;
                    for (int x = 0; x < nCand && branch; ++x)
                        for (int y = x + 1; y < nCand && branch; ++y) {
                            int a = std::min(cand[x], cand[y]), b = std::max(cand[x], cand[y]);
                            if (conflictLanePairs.count({a, b})) branch = false; // junction, not a fork
                        }
                    // Never branch at the ego's own booked lane for main
                    // following: the ego commits to its route/straightest
                    // successor there (a stopped vehicle on a diverging
                    // branch must not halt the ego forever). Branch leaders
                    // are considered downstream and for target-lane perception.
                    if (branch && routeAware && cur == egoAgent.lane) branch = false;
                }
                if (branch) {
                    for (int x = 0; x < nCand; ++x) succ[nSucc++] = cand[x];
                } else {
                    LaneId next = straightestSuccessor(cur, egoAgent.cls());
                    if (next != kNoLane) succ[nSucc++] = next;
                }
            }
            for (int si = 0; si < nSucc && qTail < 256; ++si)
                queue[qTail++] = QItem{succ[si], travelledToNext, 0.0};
        }
        std::sort(out.begin(), out.end(),
                  [](const LeaderObs& a, const LeaderObs& b) { return a.distance < b.distance; });
        if (static_cast<int>(out.size()) > collect) out.resize(static_cast<std::size_t>(collect));
    };

    struct FollowerInfo { int idx; double gap; Speed speed; };
    auto followerInLane = [&](int egoIdx, LaneId laneId, double mappedEgoFront) -> std::optional<FollowerInfo> {
        if (laneId < 0 || static_cast<std::size_t>(laneId) >= occ.size()) return std::nullopt;
        const Snapshot& ego = snap[egoIdx];
        // Ego rear mapped into this lane by true projection (M2: no arc-length
        // scaling distortion between lanes of different lengths).
        double egoRear = mappedS(ego.lane, ego.s - ego.length.si(), laneId);
        (void)mappedEgoFront;
        // Binary search for the nearest agent with front behind egoRear (list sorted by front).
        const auto& list = occ[laneId];
        std::size_t lo = 0, hi = list.size();
        while (lo < hi) {
            std::size_t mid = (lo + hi) / 2;
            if (snap[list[mid]].s < egoRear + 1e-9) lo = mid + 1; else hi = mid;
        }
        for (long long li = static_cast<long long>(lo) - 1; li >= 0; --li) {
            int idx = list[static_cast<std::size_t>(li)];
            if (idx == egoIdx) continue;
            const Snapshot& o = snap[idx];
            return FollowerInfo{idx, egoRear - o.s, o.speed};
        }
        return std::nullopt;
    };
    auto alongsideInLane = [&](int egoIdx, LaneId laneId, double mappedEgoFront) {
        if (laneId < 0 || static_cast<std::size_t>(laneId) >= occ.size()) return false;
        const Snapshot& ego = snap[egoIdx];
        double egoRear = mappedS(ego.lane, ego.s - ego.length.si(), laneId);
        // Binary search to the first agent with front past egoRear, then scan the
        // short overlapping range (fronts increase, so rear < mappedFront ends it).
        const auto& list = occ[laneId];
        std::size_t lo = 0, hi = list.size();
        while (lo < hi) {
            std::size_t mid = (lo + hi) / 2;
            if (snap[list[mid]].s > egoRear + 1e-9) hi = mid; else lo = mid + 1;
        }
        for (std::size_t li = lo; li < list.size(); ++li) {
            int idx = list[li];
            const Snapshot& o = snap[idx];
            double rear = o.s - o.length.si();
            if (rear >= mappedEgoFront - 1e-9) break;
            if (idx == egoIdx) continue;
            if (o.s > egoRear + 1e-9 && rear < mappedEgoFront - 1e-9) return true;
        }
        return false;
    };

    decisionsScratch_.assign(nAgents, Decision{});
    auto& decisions = decisionsScratch_;

    std::vector<LeaderObs> leadersBuf;
    std::vector<LeaderObs> tmpLeadersBuf;
    for (std::size_t i = 0; i < nAgents; ++i) {
        Agent& agent = agents_[i];
        const Snapshot& me = snap[i];
        const auto& params = agent.characteristics.params;
        Decision dec;
        dec.accel = agent.acceleration;

        // --- fidelity ---
        Fidelity fidelity = Fidelity::High;
        int decisionInterval = 1;
        double perceptionCap = params.lookahead.si();
        if (config_.fidelity.enabled && hasFocus_) {
            Vec2 pos = network_.lane(me.lane) ? network_.lane(me.lane)->pointAt(std::clamp(me.s - me.length.si() * 0.5, 0.0, laneLen(me.lane))) : Vec2{};
            double d = (pos - focus_).length();
            if (d <= config_.fidelity.highRadius) { fidelity = Fidelity::High; decisionInterval = 1; }
            else if (d <= config_.fidelity.mediumRadius) {
                fidelity = Fidelity::Medium; decisionInterval = std::max(1, config_.fidelity.mediumIntervalSteps);
                perceptionCap = std::min(perceptionCap, config_.fidelity.mediumPerceptionCap);
            } else {
                fidelity = Fidelity::Low; decisionInterval = std::max(1, config_.fidelity.lowIntervalSteps);
                perceptionCap = std::min(perceptionCap, config_.fidelity.lowPerceptionCap);
            }
        }
        agent.fidelityLevel = fidelity;
        if (stepIndex < agent.nextDecisionStep) {
            dec.decide = false;
            decisions[i] = dec;
            continue;
        }
        agent.nextDecisionStep = stepIndex + decisionInterval;
        dec.decide = true;

        const bool lowFidelity = (fidelity == Fidelity::Low);
        SpeedLimits limits = speedLimitsFor(agent, me.lane);
        Speed desired = desiredSpeedInLane(agent, me.lane);
        Speed vehMax = agent.desiredSpeedOverride ? minSpeed(agent.characteristics.maxSpeed, *agent.desiredSpeedOverride) : agent.characteristics.maxSpeed;

        int collect = (config_.following.kind == CarFollowingKind::IdmPlusMulti) ? std::max(1, config_.following.nLeaders) : 1;
        leaderChain(static_cast<int>(i), me.lane, me.s, perceptionCap, collect, true, leadersBuf);
        auto& leaders = leadersBuf;

        // --- relaxation state update (Dynamic / Lmrs / Static) ---
        // NEW_LEADER init happens here (OTS AbstractCarFollowingModel path);
        // the relax() decay is deferred: OTS calls relax() only when no lane
        // change was initiated/continued this step (LmrsUtil.determinePlan),
        // and instead runs an EGO_LANE_CHANGE init against the target-lane
        // leader. Headway kinds initialise from the leader's claimed
        // lane-change desire (DLC), approximated by the leader's snapshot
        // laneChangeDesire while changing, else its larger side desire.
        bool relaxPending = false;
        double initiatedDesire = 0.0;
        LaneId initiatedTarget = kNoLane;
        {
            auto& rel = agent.relaxation;
            if (!leaders.empty() && leaders[0].distance > 0) {
                if (rel.leaderId != leaders[0].id) {
                    if (config_.following.relaxation == RelaxationKind::Dynamic) {
                        rel = initDynamicRelaxation(rel, params, me.speed, leaders[0].distance, leaders[0].speed);
                    } else {
                        double leaderDlc = 0.0;
                        for (const auto& sn : snap) {
                            if (sn.id == leaders[0].id) {
                                leaderDlc = sn.changingLane ? sn.laneChangeDesire
                                                            : std::max(sn.desireLeft, sn.desireRight);
                                break;
                            }
                        }
                        rel = initHeadwayRelaxation(rel, params, config_.following.relaxation, leaderDlc);
                    }
                    rel.leaderId = leaders[0].id;
                } else {
                    relaxPending = true;
                }
            } else {
                rel.leaderId = 0;
                rel.initialized = false;
                relaxPending = true;
            }
        }

        Acceleration a = (leaders.empty() ? followingAcceleration(params, me.speed, limits, vehMax,
                                    std::span<const LeaderObs>{}, agent.relaxation, config_.following)
                                          : followingAcceleration(params, me.speed, limits, vehMax,
                                                                  std::span<const LeaderObs>{leaders.data(), leaders.size()},
                                                                  agent.relaxation, config_.following));

        // While changing lane, also follow the leader in the target lane.
        if (me.changingLane && me.laneChangeTarget != kNoLane) {
            double mappedFront = mappedS(me.lane, me.s, me.laneChangeTarget);
            leaderChain(static_cast<int>(i), me.laneChangeTarget, mappedFront, perceptionCap, 1, false, tmpLeadersBuf);
            auto& tLeaders = tmpLeadersBuf;
            if (!tLeaders.empty()) {
                SpeedLimits tLimits = speedLimitsFor(agent, me.laneChangeTarget);
                Acceleration aT = followingAcceleration(params, me.speed, tLimits, vehMax,
                                                        std::span<const LeaderObs>{tLeaders.data(), tLeaders.size()},
                                                        agent.relaxation, config_.following);
                if (aT.si() < a.si()) a = aT;
            }
        }

        // Infrastructure deceleration (lights/conflicts) on the current lane,
        // reused by the F14 lane-change rejection below (OTS LmrsUtil checks
        // approachConflicts/approachLights decel against -bCrit).
        double infraDecel = std::numeric_limits<double>::infinity();

        // --- traffic lights ---
        if (me.lane >= 0 && static_cast<std::size_t>(me.lane) < laneLights.size()) {
            for (int li : laneLights[me.lane]) {
                const TrafficLight& light = lights_[li];
                double dist = light.s - me.s;
                if (dist < -0.01 || dist > perceptionCap) continue;
                TrafficLightColor color = light.colorAt(time_);
                if (color == TrafficLightColor::Red) {
                    bool turnOnRed = false;
                    if (light.allowTurnOnRed) {
                        // Proceed on red only when the navigation successor is a turn
                        // (heading change at the lane end), not straight on.
                        LaneId succ = navigationSuccessor(agent, me.lane);
                        if (succ != kNoLane) {
                            auto* myLane = network_.lane(me.lane);
                            auto* succLane = network_.lane(succ);
                            if (myLane && succLane) {
                                double dh = std::fabs(angleDifference(succLane->headingAt(0.0), myLane->headingAt(myLane->length)));
                                turnOnRed = dh > 0.5;
                            }
                        }
                    }
                    if (!turnOnRed) {
                        Acceleration aStop = stopAcceleration(params, me.speed, limits, vehMax,
                                                              std::max(0.0, dist), agent.relaxation, config_.following);
                        infraDecel = std::min(infraDecel, aStop.si());
                        if (aStop.si() < a.si()) a = aStop;
                    }
                } else if (color == TrafficLightColor::Yellow) {
                    // Stop if comfortably able (required decel over distance-s0 <= bCrit).
                    double denom = std::max(0.1, dist - params.s0.si());
                    double required = 0.5 * me.speed.si() * me.speed.si() / denom;
                    if (required <= params.bCrit.si()) {
                        Acceleration aStop = stopAcceleration(params, me.speed, limits, vehMax,
                                                              std::max(0.0, dist), agent.relaxation, config_.following);
                        if (aStop.si() < a.si()) a = aStop;
                    }
                }
            }
        }

        // --- bus/kombi stops (dwell) ---
        for (std::size_t si = 0; si < stops_.size(); ++si) {
            const StopArea& stop = stops_[si];
            if (stop.lane != me.lane) continue;
            if ((stop.allowedClasses & classMask(me.cls)) == 0) continue;
            if (agent.servedStops.count(static_cast<int>(si))) continue;
            double dist = stop.s - me.s;
            if (agent.dwellingStop == static_cast<int>(si)) {
                if (time_ >= agent.dwellUntilTime) {
                    agent.servedStops.insert(static_cast<int>(si));
                    agent.dwellingStop = -1;
                    agent.dwellUntilTime = -1.0;
                } else if (dist > -0.01 && dist <= perceptionCap) {
                    Acceleration aStop = stopAcceleration(params, me.speed, limits, vehMax, std::max(0.0, dist),
                                                          agent.relaxation, config_.following);
                    if (aStop.si() < a.si()) a = aStop;
                }
                continue;
            }
            if (dist < -0.01 || dist > perceptionCap) continue;
            // start dwell when stopped at the stop line
            if (me.speed.si() < 0.05 && dist <= params.s0.si() + 1.5) {
                agent.dwellingStop = static_cast<int>(si);
                agent.dwellUntilTime = time_ + std::max(0.0, stop.dwellSec);
                Acceleration aStop = stopAcceleration(params, me.speed, limits, vehMax, std::max(0.0, dist),
                                                      agent.relaxation, config_.following);
                if (aStop.si() < a.si()) a = aStop;
            } else {
                Acceleration aStop = stopAcceleration(params, me.speed, limits, vehMax, std::max(0.0, dist),
                                                      agent.relaxation, config_.following);
                if (aStop.si() < a.si()) a = aStop;
            }
        }

        // --- conflicts ---
        // Evaluated on the booked lane and on the navigation-successor lane, so a
        // vehicle can yield *before* entering a junction box / merge lane rather
        // than stopping nose-to-nose inside it. Conflicting traffic is also
        // detected on predecessor (feeder) lanes of the conflicting lane when
        // moving, which prevents two vehicles entering crossing connectors in
        // the same step-window blind to each other.
        if (me.lane >= 0) {
            LaneId navSucc = navigationSuccessor(agent, me.lane);
            int candConf[64];
            bool candSideA[64];
            int nCand = 0;
            auto addCand = [&](int ci, bool sideA) {
                for (int q = 0; q < nCand; ++q) if (candConf[q] == ci) return;
                if (nCand < 64) { candConf[nCand] = ci; candSideA[nCand] = sideA; ++nCand; }
            };
            if (static_cast<std::size_t>(me.lane) < laneConflicts.size()) {
                for (int ci : laneConflicts[me.lane]) {
                    const Conflict& c0 = network_.conflicts()[ci];
                    addCand(ci, c0.laneA == me.lane);
                }
            }
            if (navSucc != kNoLane && navSucc != me.lane && navSucc >= 0 &&
                static_cast<std::size_t>(navSucc) < laneConflicts.size()) {
                for (int ci : laneConflicts[navSucc]) {
                    const Conflict& c0 = network_.conflicts()[ci];
                    if (c0.laneA == navSucc) addCand(ci, true);
                    else if (c0.laneB == navSucc) addCand(ci, false);
                }
            }
            for (int candI = 0; candI < nCand; ++candI) {
                int ci = candConf[candI];
                bool sideA = candSideA[candI];
                const Conflict& c = network_.conflicts()[ci];
                double myS = sideA ? c.sA : c.sB;
                double otherS = sideA ? c.sB : c.sA;
                LaneId otherLane = sideA ? c.laneB : c.laneA;
                LaneId myConflictLane = sideA ? c.laneA : c.laneB;
                ConflictPriority prio = sideA ? c.priorityA : c.priorityB;
                if (prio == ConflictPriority::Split) continue;
                double distTo = (myConflictLane == me.lane)
                                    ? (myS - me.s)
                                    : ((laneLen(me.lane) - me.s) + myS);
                // Conflict evaluation range: yielding decisions only become
                // relevant well within braking distance of the point; gating
                // avoids scanning feeder queues for vehicles far upstream.
                if (distTo < -0.001 || distTo > std::min(perceptionCap, 150.0)) continue;
                const double approachWindow = std::max(30.0, std::min(perceptionCap, 80.0));
                // Stop clearance: the front bumper must stop before the *near edge* of
                // the conflicting path, not at the centreline crossing point. The
                // effective stopping distance is therefore distTo minus clearance.
                double clearance = 0.5 + 0.5 * agent.characteristics.width.si();
                if (auto* ol2 = network_.lane(otherLane)) clearance += 0.5 * ol2->width;
                double distEff = distTo - clearance;
                int otherActiveArr[64];
                int nOtherActive = 0;
                int otherWaitingArr[64];
                int nOtherWaiting = 0;
                bool otherInside = false;
                // A conflicting vehicle is "active" if it is moving toward the
                // conflict point or already inside its vicinity. A vehicle stopped
                // *before* the conflict point (e.g. waiting at a yield entry or at
                // a red light) does not occupy the conflict area and must not block
                // cross traffic forever; it re-evaluates when it starts moving.
                auto considerOther = [&](int idx, double distAlong) {
                    const Snapshot& o = snap[idx];
                    if (distAlong > approachWindow) return;
                    if (distAlong < -o.length.si() - 3.0) return; // rear cleared the point
                    bool inside = distAlong < 1.0;
                    if (inside) otherInside = true;
                    if (inside || o.speed.si() > 0.5) {
                        if (nOtherActive < 64) otherActiveArr[nOtherActive++] = idx;
                    }
                    if (o.speed.si() < 0.05 && distAlong < clearance + params.s0.si() + 2.0) {
                        if (nOtherWaiting < 64) otherWaitingArr[nOtherWaiting++] = idx;
                    }
                };
                if (otherLane >= 0 && static_cast<std::size_t>(otherLane) < occ.size()) {
                    const auto& oList = occ[otherLane];
                    std::size_t startI = 0;
                    {
                        double minFront = otherS - approachWindow;
                        std::size_t lo = 0, hi = oList.size();
                        while (lo < hi) {
                            std::size_t mid = (lo + hi) / 2;
                            if (snap[oList[mid]].s > minFront) hi = mid; else lo = mid + 1;
                        }
                        startI = lo;
                    }
                    for (std::size_t oi2 = startI; oi2 < oList.size(); ++oi2) {
                        int idx = oList[oi2];
                        if (static_cast<int>(i) == idx) continue;
                        considerOther(idx, otherS - snap[idx].s);
                    }
                    // Vehicles on feeder (predecessor) lanes approaching the
                    // conflicting lane are considered by their along-path distance.
                    if (auto* ol = network_.lane(otherLane)) {
                        for (LaneId pred : ol->predecessors) {
                            if (pred < 0 || static_cast<std::size_t>(pred) >= occ.size()) continue;
                            const auto& pList = occ[pred];
                            double minFront = laneLen(pred) + otherS - approachWindow;
                            std::size_t lo = 0, hi = pList.size();
                            while (lo < hi) {
                                std::size_t mid = (lo + hi) / 2;
                                if (snap[pList[mid]].s > minFront) hi = mid; else lo = mid + 1;
                            }
                            for (std::size_t oi2 = lo; oi2 < pList.size(); ++oi2) {
                                int idx = pList[oi2];
                                if (static_cast<int>(i) == idx) continue;
                                considerOther(idx, (laneLen(pred) - snap[idx].s) + otherS);
                            }
                        }
                    }
                }
                // wait bookkeeping
                ConflictWait& wait = agent.conflictWaits[ci];
                if (wait.since < 0 && distEff < params.s0.si() + 4.0 && me.speed.si() < 0.5) wait.since = time_;
                if (me.speed.si() < 0.05 && distEff <= params.s0.si() + 1.5) {
                    wait.hasStopped = true;
                    if (wait.since < 0) wait.since = time_;
                }
                bool mustStop = false;
                switch (prio) {
                    case ConflictPriority::Priority:
                        mustStop = otherInside && nOtherActive > 0;
                        break;
                    case ConflictPriority::Yield:
                        mustStop = nOtherActive > 0;
                        break;
                    case ConflictPriority::Stop:
                        mustStop = nOtherActive > 0 || !wait.hasStopped;
                        break;
                    case ConflictPriority::AllStop: {
                        if (!wait.hasStopped) {
                            mustStop = true;
                        } else {
                            bool otherHasPriority = false;
                            for (int oai = 0; oai < nOtherActive; ++oai) { int oi = otherActiveArr[oai];
                                const Agent& other = agents_[oi];
                                auto it = other.conflictWaits.find(ci);
                                bool otherStopped = (it != other.conflictWaits.end() && it->second.hasStopped);
                                double otherSince = otherStopped ? it->second.since : std::numeric_limits<double>::infinity();
                                const Snapshot& o = snap[oi];
                                if (otherStopped) {
                                    if (otherSince < wait.since - 1e-9) otherHasPriority = true;
                                    else if (std::fabs(otherSince - wait.since) <= 1e-9 && o.id < me.id) otherHasPriority = true;
                                } else if (o.speed.si() > 0.05 && o.lane == otherLane && o.s > otherS - 12.0) {
                                    otherHasPriority = true; // imminently entering
                                }
                            }
                            // Vehicles stopped at the all-stop line are not "active"
                            // (see considerOther) but still have arrival priority:
                            // the earliest waiter goes first, the other waits.
                            if (!otherHasPriority) {
                                for (int oai = 0; oai < nOtherWaiting; ++oai) { int oi = otherWaitingArr[oai];
                                    const Agent& other = agents_[oi];
                                    auto it = other.conflictWaits.find(ci);
                                    double otherSince = (it != other.conflictWaits.end() && it->second.since >= 0)
                                                            ? it->second.since
                                                            : std::numeric_limits<double>::infinity();
                                    if (otherSince < wait.since - 1e-9 ||
                                        (std::fabs(otherSince - wait.since) <= 1e-9 && snap[oi].id < me.id)) {
                                        otherHasPriority = true;
                                        break;
                                    }
                                }
                            }
                            mustStop = otherHasPriority;
                        }
                        break;
                    }
                    case ConflictPriority::Split:
                        break;
                }
                // Deadlock break for cyclic yield (e.g. four vehicles arriving
                // simultaneously, each yielding to the next): if ego and every
                // active conflicting vehicle are stopped, the longest-waiting
                // vehicle (then lowest id) proceeds. Others remain stopped
                // because the winner is then moving / inside the conflict.
                if (mustStop && (prio == ConflictPriority::Yield || prio == ConflictPriority::Stop) &&
                    me.speed.si() < 0.05 && wait.since >= 0 && nOtherActive > 0) {
                    bool allStopped = true;
                    double earliestOther = std::numeric_limits<double>::infinity();
                    uint64_t minOtherId = std::numeric_limits<uint64_t>::max();
                    for (int oai = 0; oai < nOtherActive; ++oai) {
                        int oi = otherActiveArr[oai];
                        const Snapshot& o = snap[oi];
                        if (o.speed.si() >= 0.05) { allStopped = false; break; }
                        auto it = agents_[oi].conflictWaits.find(ci);
                        if (it != agents_[oi].conflictWaits.end() && it->second.since >= 0)
                            earliestOther = std::min(earliestOther, it->second.since);
                        minOtherId = std::min(minOtherId, o.id);
                    }
                    if (allStopped &&
                        (wait.since < earliestOther - 1e-9 ||
                         (std::fabs(wait.since - earliestOther) <= 1e-9 && me.id < minOtherId))) {
                        mustStop = false;
                    }
                }
                // Commitment: a vehicle already inside the clearance zone (it entered
                // before the conflicting vehicle became active) proceeds through
                // rather than stopping nose-to-nose inside the crossing. The other
                // vehicle sees it inside and stops before the point.
                if (mustStop && (prio == ConflictPriority::Yield || prio == ConflictPriority::Stop) && distEff < 0.0) {
                    mustStop = false;
                }
                if (mustStop) {
                    Acceleration aStop = stopAcceleration(params, me.speed, limits, vehMax,
                                                          std::max(0.05, distEff), agent.relaxation, config_.following);
                    infraDecel = std::min(infraDecel, aStop.si());
                    if (aStop.si() < a.si()) a = aStop;
                }
            }
        }

        // --- target-speed transition (approaching lane with lower limit) ---
        {
            LaneId cur = me.lane;
            double travelled = laneLen(cur) - me.s;
            LaneId visited[32];
            int visitedCount = 0;
            visited[visitedCount++] = cur;
            for (int guard = 0; guard < 32; ++guard) {
                LaneId next = navigationSuccessor(agent, cur);
                if (next == kNoLane) break;
                bool seen = false;
                for (int vi = 0; vi < visitedCount; ++vi) if (visited[vi] == next) seen = true;
                if (seen) break;
                if (visitedCount < 32) visited[visitedCount++] = next;
                Speed desiredNext = desiredSpeedInLane(agent, next);
                if (desiredNext.si() < desired.si() - 0.01 && travelled <= perceptionCap) {
                    Acceleration aT = approachTargetSpeed(params, me.speed, limits, vehMax,
                                                          travelled, desiredNext, agent.relaxation, config_.following);
                    if (aT.si() < a.si()) a = aT;
                    break;
                }
                travelled += laneLen(next);
                if (travelled > perceptionCap) break;
                cur = next;
            }
        }

        // --- courtesy for lane changers into my lane ---
        // OTS Cooperation.PASSIVE_MOVING (default): no courtesy below creep
        // speed 9 km/h. Braking is floored at -u_eff*bUrg (OTS PASSIVE floor);
        // RDTE deviation: u_eff = max(mandatory urgency, directional desire)
        // so voluntary changers (OTS urgency=0, floor would disable courtesy
        // entirely) still receive bounded cooperation at game fidelity.
        if (me.speed.si() >= 2.5) {
            for (LateralDirection dir : {LateralDirection::Left, LateralDirection::Right}) {
                auto& neigh = network_.neighbours(me.lane, dir);
                if (neigh.empty()) continue;
                LaneId adj = neigh.front();
                bool canChange = (dir == LateralDirection::Left) && network_.lane(me.lane)->canChangeLeft;
                (void)canChange;
                if (adj < 0 || static_cast<std::size_t>(adj) >= occ.size()) continue;
                for (int idx : occ[adj]) {
                    const Snapshot& ch = snap[idx];
                    if (!ch.changingLane || ch.laneChangeTarget != me.lane) continue;
                    if (ch.laneChangeDesire < params.dCoop) continue;
                    double changerRear = mappedS(adj, ch.s - ch.length.si(), me.lane);
                    double gap = changerRear - me.s;
                    if (gap > -ch.length.si() && gap < perceptionCap) {
                        Acceleration aCourtesy = synchronizationAcceleration(
                            params, me.speed, limits, vehMax, std::max(0.05, gap), ch.speed, ch.laneChangeDesire,
                            config_.following,
                            config_.following.relaxation == RelaxationKind::Dynamic ? agent.relaxation.kappa : params.kappa);
                        double chUrgency = ch.laneChangeDirection == LateralDirection::Left ? ch.urgencyLeft : ch.urgencyRight;
                        double chDesire = ch.laneChangeDirection == LateralDirection::Left ? ch.desireLeft : ch.desireRight;
                        double uEff = clamp01(std::max(chUrgency, chDesire));
                        double floorA = urgencyDecelFloor(uEff, params);
                        if (aCourtesy.si() < floorA) aCourtesy = Acceleration{floorA};
                        if (aCourtesy.si() < a.si()) a = aCourtesy;
                    }
                }
            }
        }

        // --- lane-change desires ---
        double desireByDir[2] = {0.0, 0.0}; // [Left, Right]
        double urgencyByDir[2] = {0.0, 0.0};
        LaneId targetByDir[2] = {kNoLane, kNoLane};
        if (config_.laneChangingEnabled && agent.characteristics.mayChangeLane && me.cls != GtuClass::Pedestrian &&
            me.lane >= 0) {
            const Lane* myLane = network_.lane(me.lane);
            int rp = routePositionOf(agent, me.lane);
            int idxSlow = network_.lanesFromSlowSide(me.lane);
            for (int di = 0; di < 2; ++di) {
                LateralDirection dir = di == 0 ? LateralDirection::Left : LateralDirection::Right;
                auto& neigh = network_.neighbours(me.lane, dir);
                if (neigh.empty()) continue;
                bool legal = (dir == LateralDirection::Left) ? myLane->canChangeLeft : myLane->canChangeRight;
                if (!legal) continue;
                LaneId target = neigh.front();
                auto* tLane = network_.lane(target);
                if (!tLane || !tLane->allows(me.cls)) continue;
                targetByDir[di] = target;
                double mappedFront = mappedS(me.lane, me.s, target);
                leaderChain(static_cast<int>(i), target, mappedFront, perceptionCap, 1, false, tmpLeadersBuf);
                auto& tLeaders = tmpLeadersBuf;

                // Route incentive (OTS IncentiveRoute.getDesireToLeave, n=1)
                double routeDesire = 0.0;
                if (rp >= 0 && rp + 1 < static_cast<int>(agent.route.size())) {
                    LaneId routeNext = agent.route[rp + 1];
                    bool leadsToRoute = (routeNext == target);
                    if (!leadsToRoute) {
                        for (auto succ : tLane->successors) if (succ == routeNext) leadsToRoute = true;
                    }
                    if (leadsToRoute) {
                        double x = std::max(0.0, myLane->length - me.s);
                        double d1 = 1.0 - x / std::max(1e-9, params.lookahead.si());
                        double d2;
                        if (me.speed.si() > 0.05) d2 = 1.0 - (x / me.speed.si()) / params.t0.si();
                        else d2 = (x < 2.0 ? 1.0 : 0.0);
                        routeDesire = clamp01(std::max(d1, d2));
                    }
                }

                // Lane-index restriction (voluntary moves away from slow side)
                bool awayFromSlow = (dir == overtakingSide(network_.handedness()));
                if (awayFromSlow && routeDesire <= 0.0 && agent.characteristics.maxLanesFromSlowSide >= 0 &&
                    idxSlow + 1 > agent.characteristics.maxLanesFromSlowSide) {
                    continue;
                }

                // Speed incentive (OTS IncentiveSpeedWithCourtesy, congestion rule generalised to slow side).
                // Gated on being impeded by a current-lane leader: without a slower leader there is
                // nothing to gain, and an unimpeded vehicle must not chase a faster vehicle in the
                // adjacent lane (anticipation-speed formulations implicitly focus on leaders ahead).
                double speedDesire = 0.0;
                if (!leaders.empty() && leaders[0].speed.si() < desired.si() - 0.5) {
                    double aGain = 1.0;
                    if (a.si() > 0) aGain = clamp01((params.a.si() - a.si()) / std::max(1e-9, params.a.si()));
                    Speed vCur = leaders[0].speed;
                    Speed vTarget = tLeaders.empty() ? desiredSpeedInLane(agent, target) : tLeaders[0].speed;
                    double dv = vTarget.si() - vCur.si();
                    if (dir == slowSide(network_.handedness()) && vCur.si() >= params.vCong.si()) dv = std::min(dv, 0.0);
                    speedDesire = aGain * dv / std::max(1e-9, params.vGain.si()) * params.socio;
                }

                // Stay-on-slow-lane return incentive
                double returnDesire = 0.0;
                if (dir == slowSide(network_.handedness()) && idxSlow > 0 && routeDesire <= 0.0) {
                    bool overtaking = !leaders.empty() && leaders[0].distance < 120.0 &&
                                      leaders[0].speed.si() < me.speed.si() - 1.0;
                    bool slowLaneOk = tLeaders.empty() || tLeaders[0].speed.si() >= me.speed.si() - 2.0;
                    if (!overtaking && slowLaneOk && me.speed.si() > 1.0) returnDesire = 0.7;
                }

                // Desire/Urgency aggregation (OTS LmrsUtil): mandatory = route
                // (max), voluntary = speed + return (sum), combined as
                // mandatory + lambdaV * thetaV * voluntary. Urgency = mandatory.
                double voluntary = lowFidelity ? 0.0 : (speedDesire + returnDesire);
                DesireUrgency agg = aggregateDesires(routeDesire, routeDesire, voluntary, voluntary, params);
                double desire = (di == 0 ? agg.desireLeft : agg.desireRight);
                desireByDir[di] = clamp01(desire);
                urgencyByDir[di] = clamp01(di == 0 ? agg.urgencyLeft : agg.urgencyRight);
            }
        }
        agent.desireLeft = desireByDir[0];
        agent.desireRight = desireByDir[1];
        agent.urgencyLeft = urgencyByDir[0];
        agent.urgencyRight = urgencyByDir[1];

        // Second-lane-changer gap check (OTS GapAcceptance RELAXED/INFORMED):
        // leaders in the lane beyond the target that are changing into the
        // target lane, within the range of the first target-lane leader, must
        // leave a safe gap for ego following them. Returns false to reject.
        auto secondLaneGapAccept = [&](LaneId targetLane, LateralDirection dir_, double egoFrontMapped,
                                       double desire_) -> bool {
            auto& secondNeigh = network_.neighbours(targetLane, dir_);
            if (secondNeigh.empty()) return true;
            LaneId second = secondNeigh.front();
            if (second < 0 || static_cast<std::size_t>(second) >= occ.size()) return true;
            double range = std::numeric_limits<double>::infinity();
            leaderChain(static_cast<int>(i), targetLane, egoFrontMapped, perceptionCap, 1, false, tmpLeadersBuf);
            if (!tmpLeadersBuf.empty()) range = tmpLeadersBuf[0].distance;
            const bool relaxed = config_.following.gapAcceptance == GapAcceptanceKind::Relaxed &&
                                 config_.following.relaxation == RelaxationKind::Dynamic;
            for (int idx : occ[second]) {
                const Snapshot& ch = snap[idx];
                if (ch.id == me.id) continue;
                double chFront = mappedS(second, ch.s, targetLane);
                if (chFront <= egoFrontMapped) continue; // not a leader for ego
                double gap = mappedS(second, ch.s - ch.length.si(), targetLane) - egoFrontMapped;
                if (gap > range) break;
                if (!ch.changingLane || ch.laneChangeTarget != targetLane ||
                    ch.laneChangeDirection != opposite(dir_))
                    continue;
                // First relevant second-lane changer decides (OTS loop semantics).
                if (relaxed) {
                    return isSafeGap(params, me.speed, gap, ch.speed, clamp01(desire_));
                }
                LeaderObs lead{gap, ch.speed, Length{0}, ch.id};
                std::span<const LeaderObs> sp{&lead, 1};
                Acceleration aFollow = followingAcceleration(params, me.speed, limits, vehMax, sp,
                                                             agent.relaxation, config_.following);
                return aFollow.si() >= -params.b.si() * desire_;
            }
            return true;
        };

        // --- lane change initiation / cancellation ---
        if (me.changingLane) {
            // OTS continuation leniency: while already changing in this
            // direction, LmrsUtil.acceptLaneChange evaluates the gap with
            // consideredDesire = 1.0 (not the current directional desire), so
            // a desire drop alone does not abort the manoeuvre. RDTE follows
            // both lanes while changing, so the remaining pre-edge guards are
            // the alongside veto and the (lenient, k=1) gap re-check.
            agent.laneChangeDesire = 1.0;
            if (me.laneChangeProgress < 0.5 && me.laneChangeTarget != kNoLane) {
                double mappedFront = mappedS(me.lane, me.s, me.laneChangeTarget);
                // Desire-drop cancellation (OTS replan to NONE when the
                // directional desire falls below dFree before the edge).
                int chDi = me.laneChangeDirection == LateralDirection::Left ? 0 : 1;
                if (desireByDir[chDi] < params.dFree && urgencyByDir[chDi] < params.dFree) {
                    dec.cancelLaneChange = true;
                } else if (alongsideInLane(static_cast<int>(i), me.laneChangeTarget, mappedFront)) {
                    dec.cancelLaneChange = true;
                } else if (config_.following.gapAcceptance == GapAcceptanceKind::Relaxed &&
                           config_.following.relaxation == RelaxationKind::Dynamic) {
                    leaderChain(static_cast<int>(i), me.laneChangeTarget, mappedFront, perceptionCap, 1, false, tmpLeadersBuf);
                    auto& tLeaders = tmpLeadersBuf;
                    if (!tLeaders.empty() && !isSafeGap(params, me.speed, tLeaders[0].distance, tLeaders[0].speed, 1.0))
                        dec.cancelLaneChange = true;
                    else if (!secondLaneGapAccept(me.laneChangeTarget, me.laneChangeDirection, mappedFront, 1.0))
                        dec.cancelLaneChange = true;
                }
            }
        } else if (config_.laneChangingEnabled && agent.characteristics.mayChangeLane && me.cls != GtuClass::Pedestrian) {
            // pick larger desire direction
            int bestDi = -1;
            double bestDesire = 0.0;
            for (int di = 0; di < 2; ++di) {
                if (desireByDir[di] > bestDesire) { bestDesire = desireByDir[di]; bestDi = di; }
            }
            if (bestDi >= 0 && bestDesire >= params.dFree && targetByDir[bestDi] != kNoLane) {
                LateralDirection dir = bestDi == 0 ? LateralDirection::Left : LateralDirection::Right;
                LaneId target = targetByDir[bestDi];
                double mappedFront = mappedS(me.lane, me.s, target);
                bool accept = false;
                if (alongsideInLane(static_cast<int>(i), target, mappedFront)) {
                    accept = false;
                } else if (config_.following.gapAcceptance == GapAcceptanceKind::Relaxed &&
                           config_.following.relaxation == RelaxationKind::Dynamic) {
                    double k = clamp01(bestDesire);
                    accept = true;
                    leaderChain(static_cast<int>(i), target, mappedFront, perceptionCap, 1, false, tmpLeadersBuf);
                    auto& tLeaders = tmpLeadersBuf;
                    if (!tLeaders.empty() && !isSafeGap(params, me.speed, tLeaders[0].distance, tLeaders[0].speed, k))
                        accept = false;
                    auto follower = followerInLane(static_cast<int>(i), target, mappedFront);
                    if (accept && follower) {
                        const Agent& fol = agents_[follower->idx];
                        if (!isSafeGap(fol.characteristics.params, follower->speed, follower->gap, me.speed, k))
                            accept = false;
                    }
                } else {
                    // Informed gap acceptance (OTS GapAcceptance.INFORMED)
                    accept = true;
                    double threshold = -params.b.si() * bestDesire;
                    leaderChain(static_cast<int>(i), target, mappedFront, perceptionCap, 1, false, tmpLeadersBuf);
                    auto& tLeaders = tmpLeadersBuf;
                    if (me.speed.si() > 0 && !tLeaders.empty()) {
                        Acceleration aEgo = synchronizationAcceleration(
                            params, me.speed, limits, vehMax, tLeaders[0].distance, tLeaders[0].speed, bestDesire,
                            config_.following,
                            config_.following.relaxation == RelaxationKind::Dynamic ? agent.relaxation.kappa : params.kappa);
                        if (aEgo.si() < threshold) accept = false;
                    }
                    if (accept) {
                        auto follower = followerInLane(static_cast<int>(i), target, mappedFront);
                        if (follower) {
                            const Agent& fol = agents_[follower->idx];
                            Acceleration aFollow = synchronizationAcceleration(
                                fol.characteristics.params, follower->speed, speedLimitsFor(fol, target),
                                fol.desiredSpeedOverride ? minSpeed(fol.characteristics.maxSpeed, *fol.desiredSpeedOverride) : fol.characteristics.maxSpeed,
                                follower->gap, me.speed, bestDesire, config_.following,
                                config_.following.relaxation == RelaxationKind::Dynamic ? fol.relaxation.kappa : fol.characteristics.params.kappa);
                            if (aFollow.si() < threshold) accept = false;
                        }
                    }
                }
                // F14 infrastructure rejections (OTS LmrsUtil.acceptLaneChange):
                // braking harder than bCrit for a light/conflict on the current
                // lane, or being unable to stop for a light on the target lane,
                // or a vehicle occupying a merge conflict <10 m ahead on target.
                if (accept && infraDecel < -params.bCrit.si()) accept = false;
                if (accept && static_cast<std::size_t>(target) < laneLights.size()) {
                    for (int li : laneLights[target]) {
                        const TrafficLight& light = lights_[li];
                        double distL = light.s - mappedFront;
                        if (distL < -0.01 || distL > perceptionCap) continue;
                        TrafficLightColor col = light.colorAt(time_);
                        if (col != TrafficLightColor::Red) continue;
                        double denom = std::max(0.1, distL - params.s0.si());
                        double required = 0.5 * me.speed.si() * me.speed.si() / denom;
                        if (required > params.bCrit.si()) { accept = false; break; }
                    }
                }
                if (accept && static_cast<std::size_t>(target) < laneConflicts.size()) {
                    for (int ci : laneConflicts[target]) {
                        const Conflict& c = network_.conflicts()[ci];
                        if (c.type != ConflictType::Merge) continue;
                        bool sideA = c.laneA == target;
                        double myS = sideA ? c.sA : c.sB;
                        double otherS = sideA ? c.sB : c.sA;
                        LaneId otherLane = sideA ? c.laneB : c.laneA;
                        double distM = myS - mappedFront;
                        if (distM < 0.0 || distM > 10.0) continue;
                        if (otherLane < 0 || static_cast<std::size_t>(otherLane) >= occ.size()) continue;
                        for (int oi : occ[otherLane]) {
                            const Snapshot& o = snap[oi];
                            if (o.s > otherS && o.s - o.length.si() < otherS) { accept = false; break; }
                        }
                        if (!accept) break;
                    }
                }
                if (accept) accept = secondLaneGapAccept(target, dir, mappedFront, bestDesire);
                if (accept) {
                    dec.startLaneChange = true;
                    dec.startTarget = target;
                    dec.startDirection = dir;
                    dec.startDesire = bestDesire;
                    initiatedDesire = bestDesire;
                    initiatedTarget = target;
                }
            }
        }

        // Deferred relaxation step (see block above): skipped when a lane
        // change was initiated or continued this step, in which case an
        // EGO_LANE_CHANGE init runs against the target-lane leader (OTS).
        {
            auto& rel = agent.relaxation;
            LaneId egoTarget = dec.startLaneChange ? initiatedTarget
                                                   : (me.changingLane && !dec.cancelLaneChange ? me.laneChangeTarget : kNoLane);
            double egoDesire = dec.startLaneChange ? initiatedDesire : me.laneChangeDesire;
            if (egoTarget != kNoLane && egoTarget != me.lane) {
                double mappedFront = mappedS(me.lane, me.s, egoTarget);
                leaderChain(static_cast<int>(i), egoTarget, mappedFront, perceptionCap, 1, false, tmpLeadersBuf);
                auto& tLeaders = tmpLeadersBuf;
                if (config_.following.relaxation == RelaxationKind::Dynamic) {
                    if (!tLeaders.empty() && tLeaders[0].distance > 0) {
                        rel = initDynamicRelaxation(rel, params, me.speed, tLeaders[0].distance, tLeaders[0].speed);
                        // OTS remembers the target leader as not-new.
                        rel.leaderId = tLeaders[0].id;
                    }
                } else {
                    rel = initHeadwayRelaxation(rel, params, config_.following.relaxation, egoDesire);
                }
            } else if (relaxPending) {
                relaxStep(rel, params, config_.following.relaxation, dt);
                if (rel.leaderId == 0) rel.initialized = false;
            }
        }

        dec.accel = boundAcceleration(a, agent.characteristics.maxAcceleration, agent.characteristics.minAcceleration);
        decisions[i] = dec;
    }

    // --- apply decisions + integrate ---
    for (std::size_t i = 0; i < nAgents; ++i) {
        Agent& agent = agents_[i];
        const Decision& dec = decisions[i];
        if (dec.cancelLaneChange) {
            agent.changingLane = false;
            agent.laneChangeTarget = kNoLane;
            agent.laneChangeOrigin = kNoLane;
            agent.laneChangeProgress = 0.0;
            agent.laneChangeDesire = 0.0;
        }
        if (dec.startLaneChange) {
            agent.changingLane = true;
            agent.laneChangeOrigin = agent.lane;
            agent.laneChangeTarget = dec.startTarget;
            agent.laneChangeDirection = dec.startDirection;
            agent.laneChangeDesire = dec.startDesire;
            agent.laneChangeProgress = std::max(agent.laneChangeProgress, 1e-6);
        }
        Acceleration accel = dec.accel;
        double v = agent.speed.si();
        double aSi = accel.si();
        if (!std::isfinite(aSi)) aSi = (aSi > 0 ? 1e9 : -1e9);
        double vNewRaw = v + aSi * dt;
        double travel;
        double vNew;
        if (vNewRaw < 0) {
            travel = (aSi < 0) ? (v * v / (2.0 * -aSi)) : 0.0;
            vNew = 0.0;
        } else {
            travel = v * dt + 0.5 * aSi * dt * dt;
            vNew = vNewRaw;
        }
        if (travel < 0) travel = 0;
        agent.distanceTravelled += travel;
        {
            double desiredNow = desiredSpeedInLane(agent, agent.lane).si();
            if (desiredNow > 1e-6) agent.freeFlowTime += travel / desiredNow;
        }
        agent.brakingLights = brakingLightsOn(Speed{v}, accel);

        LaneId curLane = agent.lane;
        double curS = agent.s + travel;
        double prevFront = agent.s;

        // detectors on booked lane before transitions
        for (auto& det : detectors_) {
            if (det.lane != curLane || (det.allowedClasses & classMask(agent.cls())) == 0) continue;
            if (prevFront < det.s && curS >= det.s) {
                det.count++;
                det.sumSpeed += vNew;
                if (vNew > 1e-6) { det.sumInvSpeed += 1.0 / vNew; det.harmonicCount++; }
            }
            double rearNow = curS - agent.characteristics.length.si();
            if (rearNow < det.s + det.zoneLength && curS > det.s) det.occupancyTime += dt;
        }

        // Lane-change progress + booking switch. Policy (OTS LaneBookkeeping
        // START_AND_EDGE low-speed variant): switch booking at the edge
        // (progress >= 0.5), but below 5 km/h switch immediately (START) —
        // at crawling speeds waiting for the edge deadlocks dense traffic
        // because neither lane's followers fully own the vehicle. The
        // longitudinal position transfers by true projection, not scaling.
        if (agent.changingLane) {
            double dur = agent.characteristics.params.lcDur.si();
            agent.laneChangeProgress += (dur > 0 ? dt / dur : 1.0);
            double edgeAt = (v < 5.0 / 3.6) ? 0.0 : 0.5;
            if (agent.laneChangeProgress >= edgeAt && agent.laneChangeTarget != kNoLane && curLane != agent.laneChangeTarget) {
                curS = mappedS(curLane, curS, agent.laneChangeTarget);
                curLane = agent.laneChangeTarget;
            }
            if (agent.laneChangeProgress >= 1.0) {
                agent.changingLane = false;
                agent.laneChangeTarget = kNoLane;
                agent.laneChangeOrigin = kNoLane;
                agent.laneChangeProgress = 0.0;
                agent.laneChangeDesire = 0.0;
                agent.laneChangesCompleted++;
                stats_.laneChangesCompleted++;
            }
        }

        // lane-end transitions
        for (int guard = 0; guard < 128; ++guard) {
            auto* lane = network_.lane(curLane);
            if (!lane) { agent.finished = true; break; }
            if (curS < lane->length) break;
            double excess = curS - lane->length;
            // optional replanning when off-route
            if (config_.autoReplan && agent.destinationLane) {
                int rpNow = routePositionOf(agent, curLane);
                bool offRoute = (rpNow < 0) || (rpNow + 1 >= static_cast<int>(agent.route.size()));
                if (offRoute) {
                    auto plan = findRoute(network_, curLane, *agent.destinationLane, agent.cls());
                    if (!plan.empty()) { agent.route = plan; agent.routeIndex = 0; }
                }
            }
            LaneId next = navigationSuccessor(agent, curLane);
            if (next == kNoLane) {
                agent.finished = true;
                curS = lane->length;
                break;
            }
            if (agent.changingLane && agent.laneChangeTarget != kNoLane && curLane != agent.laneChangeTarget) {
                // lane changed (booked) underneath an in-progress lateral move: cancel it
                agent.changingLane = false;
                agent.laneChangeTarget = kNoLane;
                agent.laneChangeOrigin = kNoLane;
                agent.laneChangeProgress = 0.0;
                agent.laneChangeDesire = 0.0;
            }
            curLane = next;
            curS = excess;
            int rp = routePositionOf(agent, curLane);
            if (rp >= 0) agent.routeIndex = static_cast<std::size_t>(rp);
        }

        if (v >= 0.5 && vNew < 0.5) agent.stopEvents++;

        agent.lane = curLane;
        agent.s = std::max(0.0, curS);
        agent.speed = Speed{std::max(0.0, vNew)};
        agent.acceleration = Acceleration{(agent.speed.si() - v) / dt};
        (void)prevFront;
    }

    // --- safety clamp: resolve same-lane overlaps (front-to-back) ---
    if (config_.safetyClamp) {
        std::vector<std::vector<int>> occ2(nLanes);
        for (std::size_t i = 0; i < agents_.size(); ++i) {
            auto& a = agents_[i];
            if (a.finished) continue;
            if (a.lane >= 0 && static_cast<std::size_t>(a.lane) < nLanes) occ2[a.lane].push_back(static_cast<int>(i));
        }
        for (auto& list : occ2) {
            std::sort(list.begin(), list.end(), [&](int x, int y) { return agents_[x].s < agents_[y].s; });
            for (int k = static_cast<int>(list.size()) - 2; k >= 0; --k) {
                Agent& follower = agents_[list[k]];
                Agent& leader = agents_[list[k + 1]];
                double leaderRear = leader.s - leader.characteristics.length.si();
                if (follower.s > leaderRear + 1e-9) {
                    follower.s = std::max(0.0, leaderRear);
                    if (follower.speed.si() > leader.speed.si()) follower.speed = leader.speed;
                    stats_.safetyInterventions++;
                }
            }
        }
    }

    // --- remove finished ---
    for (const auto& a : agents_) {
        if (!a.finished) continue;
        stats_.totalTravelTime += std::max(0.0, time_ - a.spawnTime);
        stats_.totalFreeFlowTime += a.freeFlowTime;
        stats_.totalDistanceTravelled += a.distanceTravelled;
        stats_.totalStops += a.stopEvents;
    }
    std::size_t before = agents_.size();
    agents_.erase(std::remove_if(agents_.begin(), agents_.end(), [](const Agent& a) { return a.finished; }), agents_.end());
    stats_.finished += (before - agents_.size());

    time_ += dt;
    stats_.steps++;
    stepCounter_++;
}

void Simulation::runSteps(int64_t n) {
    for (int64_t i = 0; i < n; ++i) step();
}
void Simulation::runUntil(double t) {
    while (time_ < t - 1e-12) step();
}

} // namespace rdte
