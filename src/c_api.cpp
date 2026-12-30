#include "rdte/c_api.h"
#include "rdte/builders.hpp"
#include "rdte/simulation.hpp"
#include <memory>
#include <vector>

struct rdte_sim {
    rdte::Simulation sim;
    static rdte::SimulationConfig makeConfig(double dt) {
        rdte::SimulationConfig c;
        c.dt = dt;
        return c;
    }
    rdte_sim(double dt, int handedness)
        : sim(rdte::Network("capi-network", handedness == 1 ? rdte::Handedness::Left : rdte::Handedness::Right),
              makeConfig(dt)) {}
};

extern "C" {

rdte_sim* rdte_create(double dt, int handedness) {
    if (!(dt > 0) || (handedness != 0 && handedness != 1)) return nullptr;
    try {
        return new rdte_sim(dt, handedness);
    } catch (...) {
        return nullptr;
    }
}
void rdte_destroy(rdte_sim* sim) { delete sim; }
const char* rdte_version(void) { return RDTE_VERSION_STR; }
int rdte_abi_version(void) { return 2; }
double rdte_time(const rdte_sim* sim) { return sim ? sim->sim.time() : -1.0; }

int rdte_add_straight_lane(rdte_sim* sim, const char* id, double x1, double y1, double x2, double y2,
                           double width, double speedLimitKmh, uint32_t classMask) {
    if (!sim || !id || width <= 0) return -1;
    auto& net = sim->sim.network();
    std::string sid = id;
    auto n1 = getOrCreateNode(net, sid + ".from", rdte::Vec2{x1, y1});
    auto n2 = getOrCreateNode(net, sid + ".to", rdte::Vec2{x2, y2});
    std::optional<rdte::Speed> limit;
    if (speedLimitKmh > 0) limit = rdte::Speed::kmh(speedLimitKmh);
    rdte::LaneId lane = rdte::addLaneWithPoints(net, sid, n1, n2, {rdte::Vec2{x1, y1}, rdte::Vec2{x2, y2}},
                                                width, 0.0, rdte::LaneKind::Road, limit, classMask);
    return static_cast<int>(lane);
}
int rdte_lane_successor(rdte_sim* sim, int fromLane, int toLane) {
    if (!sim) return 0;
    return sim->sim.network().addSuccessor(fromLane, toLane) ? 1 : 0;
}
int rdte_lane_left_neighbour(rdte_sim* sim, int lane, int neighbour) {
    if (!sim) return 0;
    auto* l = sim->sim.network().lane(lane);
    if (!l) return 0;
    l->leftNeighbours.push_back(neighbour);
    return 1;
}
int rdte_lane_right_neighbour(rdte_sim* sim, int lane, int neighbour) {
    if (!sim) return 0;
    auto* l = sim->sim.network().lane(lane);
    if (!l) return 0;
    l->rightNeighbours.push_back(neighbour);
    return 1;
}
int64_t rdte_spawn(rdte_sim* sim, int lane, double s, double speedKmh, int gtuClass) {
    if (!sim || gtuClass < 0 || gtuClass > 8) return -1;
    rdte::AgentSpec spec;
    spec.characteristics = rdte::presetCharacteristics(static_cast<rdte::GtuClass>(gtuClass));
    spec.lane = lane;
    spec.s = s;
    spec.speed = rdte::Speed::kmh(speedKmh < 0 ? 0 : speedKmh);
    auto id = sim->sim.addAgent(spec);
    return id ? static_cast<int64_t>(*id) : -1;
}
void rdte_step(rdte_sim* sim, int64_t steps) {
    if (!sim || steps <= 0) return;
    sim->sim.runSteps(steps);
}
int rdte_active_agent_count(const rdte_sim* sim) {
    return sim ? static_cast<int>(sim->sim.agents().size()) : 0;
}
uint64_t rdte_finished_count(const rdte_sim* sim) { return sim ? sim->sim.stats().finished : 0; }
int rdte_agent_state(const rdte_sim* sim, int index, double* outS, double* outSpeedKmh,
                     int* outLane, double* outWorldX, double* outWorldY) {
    if (!sim || index < 0 || index >= static_cast<int>(sim->sim.agents().size())) return 0;
    const auto& a = sim->sim.agents()[index];
    if (outS) *outS = a.s;
    if (outSpeedKmh) *outSpeedKmh = a.speed.kmh();
    if (outLane) *outLane = static_cast<int>(a.lane);
    if (outWorldX || outWorldY) {
        rdte::Vec2 p = const_cast<rdte::Simulation&>(sim->sim).agentWorldPosition(a);
        if (outWorldX) *outWorldX = p.x;
        if (outWorldY) *outWorldY = p.y;
    }
    return 1;
}
int rdte_agent_state_by_id(const rdte_sim* sim, int64_t id, double* outS, double* outSpeedKmh,
                           int* outLane, double* outWorldX, double* outWorldY,
                           int* outClass, int* outBrakingLights) {
    if (!sim) return 0;
    const rdte::Agent* found = nullptr;
    for (const auto& a : sim->sim.agents())
        if (static_cast<int64_t>(a.id) == id) { found = &a; break; }
    if (!found) return 0;
    const rdte::Agent& a = *found;
    if (outS) *outS = a.s;
    if (outSpeedKmh) *outSpeedKmh = a.speed.kmh();
    if (outLane) *outLane = static_cast<int>(a.lane);
    if (outWorldX || outWorldY) {
        rdte::Vec2 p = const_cast<rdte::Simulation&>(sim->sim).agentWorldPosition(a);
        if (outWorldX) *outWorldX = p.x;
        if (outWorldY) *outWorldY = p.y;
    }
    if (outClass) *outClass = static_cast<int>(a.cls());
    if (outBrakingLights) *outBrakingLights = a.brakingLights ? 1 : 0;
    return 1;
}

} // extern "C"
