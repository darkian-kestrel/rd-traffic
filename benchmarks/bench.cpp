#include "rdte/builders.hpp"
#include "rdte/routing.hpp"
#include "rdte/simulation.hpp"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>

using namespace rdte;

// Usage: rdte_bench [agents] [steps] [junction]
// Default: straight two-lane highway platoon (car-following hot path).
int main(int argc, char** argv) {
    int nAgents = argc > 1 ? std::atoi(argv[1]) : 500;
    int nSteps = argc > 2 ? std::atoi(argv[2]) : 2000;
    bool junction = argc > 3 && std::strcmp(argv[3], "junction") == 0;

    Simulation sim = [&]() {
        if (junction) {
            Network net("bench-junction", Handedness::Left);
            JunctionOptions opt;
            opt.armLength = 400;
            opt.speedLimit = Speed::kmh(50);
            auto j = buildFourWayJunction(net, "j", {0, 0}, opt);
            Simulation s(std::move(net), SimulationConfig{}, 1);
            for (int arm = 0; arm < 4; ++arm) {
                Generator gen;
                gen.lane = j.approach[arm];
                gen.characteristics = carCharacteristics();
                gen.meanHeadwaySec = 5.0;
                gen.spawnSpeedKmh = 40;
                gen.route = findRoute(s.network(), j.approach[arm], j.exit[(arm + 2) % 4], GtuClass::Car);
                s.addGenerator(gen);
            }
            return s;
        }
        Network net("bench-hwy", Handedness::Right);
        double roadLen = std::max(20000.0, 200.0 + nAgents * 35.0 + 10000.0);
        auto road = buildTwoWayRoad(net, "h", {0, 0}, {roadLen, 0}, 2, 3.5, Speed::kmh(110));
        LaneId slow = kNoLane;
        for (auto id : road.aToB) if (net.lanesFromSlowSide(id) == 0) slow = id;
        Simulation s(std::move(net), SimulationConfig{}, 1);
        double gap = 35.0;
        for (int i = 0; i < nAgents; ++i) {
            AgentSpec spec;
            spec.characteristics = carCharacteristics();
            spec.lane = slow;
            spec.s = 100 + i * gap;
            spec.speed = Speed::kmh(90);
            s.addAgent(spec);
        }
        return s;
    }();

    auto t0 = std::chrono::steady_clock::now();
    double agentSteps = 0;
    for (int i = 0; i < nSteps; ++i) {
        agentSteps += static_cast<double>(sim.agents().size());
        sim.step();
    }
    auto t1 = std::chrono::steady_clock::now();
    double secs = std::chrono::duration<double>(t1 - t0).count();
    std::printf("mode=%s steps=%d active=%zu spawned=%llu finished=%llu time=%.3fs agent-steps/s=%.0f (sim time %.0fs, dt=%.2f)\n",
                junction ? "junction" : "highway", nSteps, sim.agents().size(),
                (unsigned long long)sim.stats().spawned, (unsigned long long)sim.stats().finished, secs,
                secs > 0 ? agentSteps / secs : 0, sim.time(), sim.dt());
    return 0;
}
