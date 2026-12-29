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

    RelaxationState relaxation{};
    Fidelity fidelityLevel = Fidelity::High;
    int64_t nextDecisionStep = 0;
    bool finished = false;
    double distanceTravelled = 0.0;
    uint64_t laneChangesCompleted = 0;
    std::map<int, ConflictWait> conflictWaits;
    // bus/kombi stop state
    std::set<int> servedStops;
    int dwellingStop = -1;
    double dwellUntilTime = -1.0;

    [[nodiscard]] double frontS() const { return s; }
    [[nodiscard]] double rearS() const { return s - characteristics.length.si(); }
    [[nodiscard]] GtuClass cls() const { return characteristics.cls; }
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

struct Generator {
    LaneId lane = kNoLane;
    VehicleCharacteristics characteristics{};
    double meanHeadwaySec = 5.0;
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
};

struct SimulationStats {
    uint64_t spawned = 0;
    uint64_t finished = 0;
    uint64_t laneChangesCompleted = 0;
    uint64_t safetyInterventions = 0;
    uint64_t generatorBlockedAttempts = 0;
    int64_t steps = 0;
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
    int addTrafficLight(TrafficLight light);
    int addDetector(LaneId lane, double s, uint32_t allowedClasses = allClassMask());
    int addStopArea(StopArea stop);
    [[nodiscard]] const std::vector<StopArea>& stopAreas() const { return stops_; }
    bool setTrafficLightManualColor(int index, std::optional<TrafficLightColor> color);
    [[nodiscard]] TrafficLightColor trafficLightColor(int index) const;

    void setFocusPoint(Vec2 focus) { focus_ = focus; hasFocus_ = true; }
    void clearFocusPoint() { hasFocus_ = false; }

    // One fixed step. Ordering (documented contract):
    //  1. generators whose departure time has arrived try to spawn
    //  2. an immutable perception snapshot is taken
    //  3. every agent decides acceleration / lane-change initiation from the snapshot
    //  4. accelerations are integrated ballistically; lane changes progress;
    //     agents crossing a lane end move to their navigation successor
    //  5. optional safety clamp resolves any remaining same-lane overlaps
    //  6. finished agents are removed; time advances by dt
    void step();
    void runSteps(int64_t n);
    void runUntil(double t);

    [[nodiscard]] const Agent* findAgent(uint64_t id) const;
    [[nodiscard]] Vec2 agentWorldPosition(const Agent& agent) const;
    [[nodiscard]] Vec2 agentWorldPosition(uint64_t id) const;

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
    std::vector<TrafficLight> lights_;
    std::vector<Detector> detectors_;
    std::vector<StopArea> stops_;
    SimulationStats stats_{};
    uint64_t nextAgentId_ = 1;
    uint64_t nextGeneratorStream_ = 1000;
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
    bool entryGapFree(const VehicleCharacteristics& c, LaneId lane, double frontS, double requiredGap) const;
};

} // namespace rdte
