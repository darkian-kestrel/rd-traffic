#pragma once
#include "car_following.hpp"
#include "network.hpp"
#include "rng.hpp"
#include "traffic_control.hpp"
#include <map>
#include <set>
#include <string>

namespace rdte {

enum class Fidelity { High, Medium, Low };

struct FidelitySettings {
    bool enabled = false;
    double highRadius = 150.0;
    double mediumRadius = 450.0;
    int mediumIntervalSteps = 2;
    int lowIntervalSteps = 5;
    double mediumPerceptionCap = 200.0;
    double lowPerceptionCap = 120.0;
};

struct SimulationConfig {
    double dt = 0.5;
    CarFollowingConfig following{};
    bool laneChangingEnabled = true;
    bool safetyClamp = true;
    bool autoReplan = false;
    FidelitySettings fidelity{};
};

struct ConflictWait {
    double since = -1;
    bool hasStopped = false;
};

struct Agent {
    uint64_t id = 0;
    std::string externalId;
    VehicleCharacteristics characteristics{};
    LaneId lane = kNoLane;          // booked lane (origin lane during first half of a lane change)
    double s = 0.0;                 // longitudinal position of FRONT bumper along booked lane [m]
    Speed speed{};
    Acceleration acceleration{};
    std::vector<LaneId> route;      // inclusive lane sequence; may be empty (navigate straightest)
    std::optional<LaneId> destinationLane;
    std::size_t routeIndex = 0;
    std::optional<Speed> desiredSpeedOverride;

    // lane change state
    bool changingLane = false;
    LaneId laneChangeTarget = kNoLane;
    LaneId laneChangeOrigin = kNoLane;
    LateralDirection laneChangeDirection = LateralDirection::Right;
    double laneChangeProgress = 0.0; // 0..1
    double laneChangeDesire = 0.0;
    double desireLeft = 0.0;         // last computed desires (snapshot-visible for courtesy)
    double desireRight = 0.0;
    double urgencyLeft = 0.0;        // mandatory desires (Desire/Urgency aggregation, OTS LmrsUtil)
    double urgencyRight = 0.0;

    RelaxationState relaxation{};
    Fidelity fidelityLevel = Fidelity::High;
    int64_t nextDecisionStep = 0;
    bool finished = false;
    double distanceTravelled = 0.0;
    double spawnTime = 0.0;       // simulation time at addAgent
    double freeFlowTime = 0.0;    // accumulated travel / desired-speed time (delay baseline)
    uint64_t stopEvents = 0;      // RDTE stop count: speed crossings >=0.5 -> <0.5 m/s
    bool brakingLights = false;   // OTS VehicleModel braking-light rule (last decided accel)
    uint64_t laneChangesCompleted = 0;
    std::map<int, ConflictWait> conflictWaits;
    // bus/kombi stop state
    std::set<int> servedStops;
    int dwellingStop = -1;
    double dwellUntilTime = -1.0;

    [[nodiscard]] double frontS() const { return s; }
    [[nodiscard]] double rearS() const { return s - characteristics.length.si(); }
    [[nodiscard]] GtuClass cls() const { return characteristics.cls; }
    // Turn-indicator state for rendering/adapters (M7): 0 = off, 1 = left, 2 = right.
    // On while a lane change in that direction is in progress (OTS sets signals
    // from the lane-change direction; RDTE's lateral manoeuvre is the signal).
    [[nodiscard]] int indicatorState() const {
        if (!changingLane) return 0;
        return laneChangeDirection == LateralDirection::Left ? 1 : 2;
    }
    // Urgency of the in-progress lane change (mandatory desire toward the target side).
    [[nodiscard]] double laneChangeUrgency() const {
        return laneChangeDirection == LateralDirection::Left ? urgencyLeft : urgencyRight;
    }
};

struct AgentSpec {
    VehicleCharacteristics characteristics{};
    LaneId lane = kNoLane;
    double s = 0.0;
    Speed speed{};
    std::vector<LaneId> route;
    std::optional<LaneId> destinationLane;
    std::optional<Speed> desiredSpeedOverride;
    std::string externalId;
};

enum class HeadwayDistribution { Exponential, Constant, Uniform, Triangular, LogNormal };

struct Generator {
    LaneId lane = kNoLane;
    VehicleCharacteristics characteristics{};
    double meanHeadwaySec = 5.0;
    // Headway distribution over this generator's own RNG stream. Exponential
    // (default) uses meanHeadwaySec; Constant likewise; Uniform/Triangular use
    // [headwayMinSec, headwayMaxSec] (mode = meanHeadwaySec clamped inside);
    // LogNormal draws exp(N(mu,sigma)) with median meanHeadwaySec.
    HeadwayDistribution headwayKind = HeadwayDistribution::Exponential;
    double headwayMinSec = 1.0;
    double headwayMaxSec = 10.0;
    double headwaySigma = 0.5; // LogNormal sigma
    // If > 0, each spawned agent's maxSpeed is drawn from a normal
    // distribution (base characteristics speed, this std in km/h), truncated
    // to [1 km/h, 2x base] — mirrors OTS template distributions such as the
    // truck Normal(90, 2.5) km/h max speed.
    double maxSpeedStdKmh = 0.0;
    double spawnSpeedKmh = 50.0;
    std::vector<LaneId> route;
    std::optional<LaneId> destinationLane;
    uint64_t rngStreamId = 0;
    Rng rng{};
    double nextDepartureTime = 0.0;
    bool active = true;
    uint64_t spawned = 0;
    uint64_t blockedAttempts = 0;
};

// OD demand cell (M4, OTS OdMatrix analogue at game fidelity): vehicles of a
// class appear on an origin lane and travel to a destination lane. Each cell
// has its own exponential departure process on its own RNG stream with
// effective mean headway meanHeadwaySec / rateWeight (rateWeight > 1 raises
// the rate), so cells sharing an origin add their rates. The route is
// computed with findRoute at spawn time (deterministic given the network);
// cells whose origin cannot reach the destination are counted as failed and
// spawn nothing (explicit, never a silent wrong-direction spawn).
struct OdCell {
    std::string id;
    LaneId originLane = kNoLane;
    LaneId destinationLane = kNoLane;
    VehicleCharacteristics characteristics{};
    double meanHeadwaySec = 10.0; // mean inter-departure time for this cell alone
    double rateWeight = 1.0;      // relative share when cells share an origin stream
    double spawnSpeedKmh = 50.0;
    double maxSpeedStdKmh = 0.0;  // per-spawn normal variation of max speed (like Generator)
};

struct OdDemandState {
    OdCell cell;
    Rng rng{};
    uint64_t rngStreamId = 0;
    double nextDepartureTime = 0.0;
    bool active = true;
    uint64_t spawned = 0;
    uint64_t blockedAttempts = 0;
    uint64_t failedRoutes = 0;
};

// Scheduled public-transport service (M4, decision D7 resolved yes): a line
// departs deterministically at firstDepartureTime + k*headwaySec on a lane,
// travelling a fixed route/destination and serving StopAreas along it via
// the normal dwell machinery. Unlike a Generator there is no RNG in the
// timetable: if the entry gap is blocked the departure is retried on the
// following steps (delayed, counted in missedAttempts) rather than dropped,
// mirroring OTS BusSchedule force-departure intent at game fidelity.
struct PtSchedule {
    std::string id;
    LaneId lane = kNoLane;
    VehicleCharacteristics characteristics{};
    double spawnSpeedKmh = 40.0;
    std::vector<LaneId> route;
    std::optional<LaneId> destinationLane;
    double firstDepartureTime = 0.0;
    double headwaySec = 300.0;
    double nextDepartureTime = 0.0; // stamped by Simulation::addPtSchedule
    uint64_t departures = 0;
    uint64_t missedAttempts = 0;
    bool active = true;
};

struct StopArea {
    std::string id;
    LaneId lane = kNoLane;
    double s = 0.0; // stop line position (front bumper target)
    double dwellSec = 8.0;
    uint32_t allowedClasses = classMask(GtuClass::Bus); // classes that serve this stop
};

struct Detector {
    LaneId lane = kNoLane;
    double s = 0.0;
    uint64_t count = 0;
    uint32_t allowedClasses = allClassMask();
    // Extended measurements (OTS LoopDetector analogues): passage speeds are
    // sampled at the crossing step (post-integration speed); occupancy is the
    // accumulated agent-time with the vehicle interval overlapping the zone
    // [s, s+zoneLength] divided by elapsed time since creation.
    double zoneLength = 4.0;
    double createdAtTime = -1.0; // <0 until Simulation stamps it
    double sumSpeed = 0.0;       // m/s over counted passages
    double sumInvSpeed = 0.0;    // sum of 1/v over passages with v > 1e-6
    uint64_t harmonicCount = 0;
    double occupancyTime = 0.0;  // seconds of zone occupancy

    [[nodiscard]] double meanSpeedKmh() const {
        return count > 0 ? (sumSpeed / static_cast<double>(count)) * 3.6 : 0.0;
    }
    [[nodiscard]] double harmonicMeanSpeedKmh() const {
        return harmonicCount > 0 ? (static_cast<double>(harmonicCount) / sumInvSpeed) * 3.6 : 0.0;
    }
    [[nodiscard]] double occupancy(double now) const {
        double elapsed = createdAtTime >= 0 ? now - createdAtTime : 0.0;
        return elapsed > 1e-9 ? occupancyTime / elapsed : 0.0;
    }
};

struct SimulationStats {
    uint64_t spawned = 0;
    uint64_t finished = 0;
    uint64_t laneChangesCompleted = 0;
    uint64_t safetyInterventions = 0;
    uint64_t generatorBlockedAttempts = 0;
    int64_t steps = 0;
    // Completed-trip indicators accumulated when agents leave the network
    // (finished==0 until then). Delay uses each agent's accumulated
    // free-flow time (travel distance / desired speed) as its baseline.
    double totalTravelTime = 0.0;
    double totalFreeFlowTime = 0.0;
    double totalDistanceTravelled = 0.0;
    uint64_t totalStops = 0;
    uint64_t odSpawned = 0;
    uint64_t odFailedRoutes = 0;
    uint64_t scheduledDepartures = 0;
    uint64_t scheduledMissedAttempts = 0;

    [[nodiscard]] double meanTravelTime() const {
        return finished > 0 ? totalTravelTime / static_cast<double>(finished) : 0.0;
    }
    [[nodiscard]] double meanTripLength() const {
        return finished > 0 ? totalDistanceTravelled / static_cast<double>(finished) : 0.0;
    }
    [[nodiscard]] double totalDelay() const { return totalTravelTime - totalFreeFlowTime; }
    [[nodiscard]] double meanDelay() const {
        return finished > 0 ? totalDelay() / static_cast<double>(finished) : 0.0;
    }
    [[nodiscard]] double meanStopsPerTrip() const {
        return finished > 0 ? static_cast<double>(totalStops) / static_cast<double>(finished) : 0.0;
    }
};

class Simulation {
public:
    Simulation(Network network, SimulationConfig config = {}, uint64_t seed = 1);
    Simulation(const Simulation&) = delete;
    Simulation& operator=(const Simulation&) = delete;
    Simulation(Simulation&&) = default;
    Simulation& operator=(Simulation&&) = default;

    [[nodiscard]] const Network& network() const { return network_; }
    [[nodiscard]] Network& network() { return network_; }
    [[nodiscard]] const SimulationConfig& config() const { return config_; }
    [[nodiscard]] double time() const { return time_; }
    [[nodiscard]] double dt() const { return config_.dt; }
    [[nodiscard]] const std::vector<Agent>& agents() const { return agents_; }
    [[nodiscard]] const SimulationStats& stats() const { return stats_; }
    [[nodiscard]] const std::vector<Detector>& detectors() const { return detectors_; }
    [[nodiscard]] const std::vector<TrafficLight>& trafficLights() const { return lights_; }
    [[nodiscard]] const char* version() const;

    // Returns agent id, or nullopt if placement is invalid / overlaps another agent.
    std::optional<uint64_t> addAgent(const AgentSpec& spec);
    int addGenerator(Generator gen);
    int addOdDemand(OdCell cell);
    int addPtSchedule(PtSchedule schedule);
    [[nodiscard]] const std::vector<OdDemandState>& odDemands() const { return odDemands_; }
    [[nodiscard]] const std::vector<PtSchedule>& ptSchedules() const { return ptSchedules_; }

    // Instantaneous space-mean indicators over a lane segment [s0, s1]
    // (M5 space-time region analogue): vehicles whose interval overlaps the
    // segment, their mean speed, and density (veh/km over the segment).
    struct RegionStats {
        uint64_t count = 0;
        double meanSpeedKmh = 0.0;
        double densityPerKm = 0.0;
        double segmentLengthM = 0.0;
    };
    [[nodiscard]] RegionStats regionStats(LaneId lane, double s0, double s1) const;
    int addTrafficLight(TrafficLight light);
    int addDetector(LaneId lane, double s, uint32_t allowedClasses = allClassMask());
    int addStopArea(StopArea stop);
    [[nodiscard]] const std::vector<StopArea>& stopAreas() const { return stops_; }
    bool setTrafficLightManualColor(int index, std::optional<TrafficLightColor> color);
    [[nodiscard]] TrafficLightColor trafficLightColor(int index) const;

    void setFocusPoint(Vec2 focus) { focus_ = focus; hasFocus_ = true; }
    void clearFocusPoint() { hasFocus_ = false; }

    // One fixed step. Ordering (documented contract):
    //  1. generators, OD demand cells and scheduled PT departures whose
    //     time has arrived try to spawn (each on its own RNG stream)
    //  2. an immutable perception snapshot is taken
    //  3. every agent decides acceleration / lane-change initiation from the snapshot
    //  4. accelerations are integrated ballistically; lane changes progress;
    //     agents crossing a lane end move to their navigation successor
    //  5. optional safety clamp resolves any remaining same-lane overlaps
    //  6. finished agents are removed; time advances by dt
    void step();
    void runSteps(int64_t n);
    void runUntil(double t);

    // Resets SimulationStats (counters and completed-trip indicators) without
    // touching agents, time or the internal step counter. Used between the
    // warm-up and measurement phases of a replication.
    void clearStatistics();

    [[nodiscard]] const Agent* findAgent(uint64_t id) const;
    [[nodiscard]] Vec2 agentWorldPosition(const Agent& agent) const;
    [[nodiscard]] Vec2 agentWorldPosition(uint64_t id) const;
    // Travel heading (radians, atan2 convention) at the agent centre on its
    // booked lane; blended toward the target lane heading while changing
    // (rendering/adapter state export, M7).
    [[nodiscard]] double agentHeading(const Agent& agent) const;
    [[nodiscard]] double agentHeading(uint64_t id) const;

private:
    struct Snapshot {
        uint64_t id = 0;
        LaneId lane = kNoLane;
        double s = 0.0;
        Speed speed{};
        Length length{};
        GtuClass cls = GtuClass::Car;
        bool changingLane = false;
        LaneId laneChangeTarget = kNoLane;
        LaneId laneChangeOrigin = kNoLane;
        LateralDirection laneChangeDirection = LateralDirection::Right;
        double laneChangeDesire = 0.0;
        double laneChangeProgress = 0.0;
        double desireLeft = 0.0, desireRight = 0.0;
        double urgencyLeft = 0.0, urgencyRight = 0.0;
    };
    struct Decision {
        Acceleration accel{};
        bool decide = true;
        // lane change initiation request decided this step
        bool startLaneChange = false;
        LaneId startTarget = kNoLane;
        LateralDirection startDirection = LateralDirection::Right;
        double startDesire = 0.0;
        bool cancelLaneChange = false;
    };

    Network network_;
    SimulationConfig config_;
    uint64_t seed_ = 1;
    double time_ = 0.0;
    std::vector<Agent> agents_;
    std::vector<Generator> generators_;
    std::vector<OdDemandState> odDemands_;
    std::vector<PtSchedule> ptSchedules_;
    uint64_t nextOdStream_ = 5000;
    std::vector<TrafficLight> lights_;
    std::vector<Detector> detectors_;
    std::vector<StopArea> stops_;
    SimulationStats stats_{};
    uint64_t nextAgentId_ = 1;
    uint64_t nextGeneratorStream_ = 1000;
    int64_t stepCounter_ = 0; // monotonic step index (independent of stats_.steps)
    Vec2 focus_{};
    bool hasFocus_ = false;

    // Reusable per-step scratch buffers (avoid repeated allocation in the hot loop).
    std::vector<Snapshot> snapScratch_;
    std::vector<Decision> decisionsScratch_;
    std::vector<std::vector<int>> occScratch_;
    std::vector<std::vector<int>> laneConflictsScratch_;
    std::vector<std::vector<int>> laneLightsScratch_;

    // helpers (implemented in simulation.cpp)
    SpeedLimits speedLimitsFor(const Agent& agent, LaneId lane) const;
    Speed desiredSpeedInLane(const Agent& agent, LaneId lane) const;
    LaneId navigationSuccessor(const Agent& agent, LaneId fromLane) const;
    LaneId straightestSuccessor(LaneId fromLane, GtuClass cls) const;
    int routePositionOf(const Agent& agent, LaneId lane) const;
    void processGenerators();
    void processOdDemand();
    void processPtSchedules();
    bool entryGapFree(const VehicleCharacteristics& c, LaneId lane, double frontS, double requiredGap) const;
};

// Replication helper (RDTE-native convention replacing DSOL replications):
// for each replication r, `make(seed)` builds a fresh Simulation seeded with
// `baseSeed + r`; the simulation is warmed up for warmupSec (statistics then
// cleared), run for runSec, and its stats returned. Same inputs give
// identical results (per-replication streams are independent).
template <typename Factory>
inline std::vector<SimulationStats> runReplications(int nReplications, uint64_t baseSeed, double warmupSec,
                                                    double runSec, Factory&& make) {
    std::vector<SimulationStats> out;
    for (int r = 0; r < nReplications; ++r) {
        Simulation sim = make(baseSeed + static_cast<uint64_t>(r));
        if (warmupSec > 0) {
            sim.runUntil(sim.time() + warmupSec);
            sim.clearStatistics();
        }
        if (runSec > 0) sim.runUntil(sim.time() + runSec);
        out.push_back(sim.stats());
    }
    return out;
}

} // namespace rdte
