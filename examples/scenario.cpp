#include "rdte/builders.hpp"
#include "rdte/routing.hpp"
#include "rdte/simulation.hpp"
#include <cstdio>

using namespace rdte;

// Headless smoke scenario: a signalised four-way junction in left-hand traffic
// (Zimbabwe-style) with cars arriving from all arms and driving straight through.
int main() {
    Network net("harare-junction", Handedness::Left);
    JunctionOptions opt;
    opt.armLength = 250;
    opt.speedLimit = Speed::kmh(50);
    opt.trafficLights = true;
    auto j = buildFourWayJunction(net, "j", {0, 0}, opt);
    auto errs = net.validate();
    if (!errs.empty()) {
        for (auto& e : errs) std::printf("network error: %s\n", e.c_str());
        return 1;
    }
    SimulationConfig cfg;
    cfg.dt = 0.5;
    Simulation sim(std::move(net), cfg, 12345);
    for (auto& tl : j.trafficLights) sim.addTrafficLight(tl);
    // Detector on east exit
    sim.addDetector(j.exit[0], 100);

    // One car generator (straight through) and one kombi generator (turning) per arm.
    // Total demand ~ (1/14 + 1/70) veh/s per arm ≈ 1230 veh/h across the junction.
    for (int arm = 0; arm < 4; ++arm) {
        for (int kind = 0; kind < 2; ++kind) {
            int to = kind == 0 ? (arm + 2) % 4 : (arm + 1) % 4;
            Generator gen;
            gen.lane = j.approach[arm];
            gen.characteristics = kind == 0 ? carCharacteristics() : kombiCharacteristics();
            gen.meanHeadwaySec = kind == 0 ? 14.0 : 70.0;
            gen.spawnSpeedKmh = 40;
            gen.route = findRoute(sim.network(), j.approach[arm], j.exit[to], gen.characteristics.cls);
            gen.destinationLane = j.exit[to];
            sim.addGenerator(gen);
        }
    }

    std::printf("t(s) active finished laneChanges safetyInterventions eastDetector\n");
    for (int sec = 0; sec < 300; sec += 10) {
        sim.runSteps(20);
        std::printf("%.0f %zu %llu %llu %llu %llu\n", sim.time(), sim.agents().size(),
                    (unsigned long long)sim.stats().finished, (unsigned long long)sim.stats().laneChangesCompleted,
                    (unsigned long long)sim.stats().safetyInterventions,
                    (unsigned long long)(sim.detectors().empty() ? 0 : sim.detectors()[0].count));
    }
    std::printf("done: spawned=%llu finished=%llu blocked=%llu\n",
                (unsigned long long)sim.stats().spawned, (unsigned long long)sim.stats().finished,
                (unsigned long long)sim.stats().generatorBlockedAttempts);
    int shown = 0;
    for (auto& a : sim.agents()) {
        if (shown++ >= 20) break;
        Vec2 p = sim.agentWorldPosition(a);
        std::printf("agent %llu class=%s lane=%s s=%.1f v=%.1fkm/h pos=(%.1f,%.1f)\n",
                    (unsigned long long)a.id, gtuClassName(a.cls()), sim.network().lane(a.lane)->id.c_str(), a.s,
                    a.speed.kmh(), p.x, p.y);
    }
    return 0;
}
