// Headless Godot-adapter contract consumer (M7 evidence).
//
// This program intentionally uses ONLY the public C ABI (rdte/c_api.h) — no
// C++ core headers — exactly as a Godot GDExtension adapter would. It plays
// the game-loop role an adapter plays inside Godot:
//
//   _ready()      -> rdte_create / rdte_create_from_network_file
//   _process(dt)  -> fixed-step accumulator calling rdte_step
//   per frame     -> poll agents BY STABLE ID (rdte_agent_state_ext) and map
//                    (worldX, worldY, heading, braking, indicator) onto
//                    render transforms
//   _exit_tree()  -> rdte_destroy (same thread that created the sim)
//
// A real GDExtension binding adds only the Godot-side node bookkeeping
// around this exact call pattern (see adapters/godot/README.md); the
// simulation contract exercised here is the adapter contract.
#include "rdte/c_api.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {
int failures = 0;
void expect(bool cond, const char* what) {
    std::printf("%s  %s\n", cond ? "ok  " : "FAIL", what);
    if (!cond) failures++;
}

struct RenderState {
    int64_t id;
    double x, y, headingRad;
    double speedKmh;
    int lane;
    int braking;
    int indicator; // 0 off, 1 left, 2 right
};
bool poll(const rdte_sim* sim, int64_t id, RenderState& out) {
    double s = 0, v = 0, x = 0, y = 0, h = 0;
    int lane = -1, cls = -1, brake = 0, ind = 0;
    if (rdte_agent_state_ext(sim, id, &s, &v, &lane, &x, &y, &h, &cls, &brake, &ind) != 1) return false;
    out = RenderState{id, x, y, h, v, lane, brake, ind};
    return true;
}
} // namespace

int main(int argc, char** argv) {
    expect(rdte_abi_version() >= 3, "C ABI version >= 3 (id query, ext state, lifecycle access)");

    rdte_sim* sim = nullptr;
    int slowLane = -1, fastLane = -1;
    if (argc > 1) {
        // File-driven world: stable ids + handedness come from the network file.
        sim = rdte_create_from_network_file(argv[1], 0.5);
        expect(sim != nullptr, "consumer creates sim from RDTE-NETWORK file");
        if (!sim) return 1;
        expect(rdte_lane_count(sim) > 0, "imported network has lanes");
        expect(rdte_network_error_count(sim) == 0, "imported network validates clean");
        char buf[128] = {};
        expect(rdte_lane_external_id(sim, 0, buf, sizeof(buf)) == 1 && buf[0] != '\0',
               "stable external lane id readable through ABI");
        std::printf("    lane 0 external id: %s\n", buf);
        rdte_destroy(sim);
        sim = nullptr;
    }

    // Programmatic LHT world (Zimbabwe): drive on the left, slow lane at y=0.
    sim = rdte_create(0.5, 1); // handedness 1 = left-hand traffic
    expect(sim != nullptr, "consumer creates LHT sim");
    slowLane = rdte_add_straight_lane(sim, "main.slow", 0, 0, 3000, 0, 3.5, 100, 0x1FF);
    fastLane = rdte_add_straight_lane(sim, "main.fast", 0, 3.5, 3000, 3.5, 3.5, 100, 0x1FF);
    expect(slowLane >= 0 && fastLane >= 0, "consumer adds lanes");
    // In LHT the fast (overtaking) lane is to the RIGHT of travel (eastbound,
    // +y is left/north here, so fast lane sits at y=3.5 = left of slow lane
    // centreline... neighbour directions follow geometry: slow lane's left
    // neighbour is the fast lane). Link both ways for lane changing.
    rdte_lane_left_neighbour(sim, slowLane, fastLane);
    rdte_lane_right_neighbour(sim, fastLane, slowLane);
    rdte_lane_successor(sim, slowLane, slowLane); // self-link harmless no-op guard
    char laneId[64] = {};
    expect(rdte_lane_external_id(sim, fastLane, laneId, sizeof(laneId)) == 1 &&
               std::string(laneId) == "main.fast",
           "lane external id round-trips through ABI");

    // Traffic light (manual) ahead on the slow lane + a feeder generator.
    int light = rdte_add_traffic_light(sim, slowLane, 1200, 30, 3, 30, 0);
    expect(light >= 0, "consumer adds traffic light via ABI");
    expect(rdte_add_generator(sim, slowLane, 0 /*Car*/, 20.0, 50.0) >= 0, "consumer adds generator via ABI");

    int64_t kombi = rdte_spawn_ex(sim, slowLane, 400, 40, 1 /*Bus/kombi*/, "kombi-1");
    int64_t car = rdte_spawn_ex(sim, slowLane, 250, 90, 0 /*Car*/, "car-1");
    expect(kombi > 0 && car > 0, "consumer spawns agents with stable external ids");

    // Game-loop style fixed-step accumulator (e.g. from Godot _process).
    double accumulator = 0.0;
    bool sawBrake = false, sawIndicator = false, headingOk = true;
    RenderState carState{}, kombiState{};
    for (int frame = 0; frame < 400; ++frame) {
        accumulator += 0.5; // one render frame of 0.5 s
        while (accumulator >= 0.5) {
            rdte_step(sim, 1);
            accumulator -= 0.5;
        }
        if (poll(sim, car, carState)) {
            if (carState.braking) sawBrake = true;
            if (carState.indicator != 0) sawIndicator = true;
            if (std::fabs(carState.headingRad) > 0.6) headingOk = false; // eastbound throughout
        }
        (void)poll(sim, kombi, kombiState);
        if (frame == 60) {
            // External control hook: hold the slow lane at red, then release.
            rdte_set_traffic_light_manual(sim, light, 0 /*Red*/);
        }
        if (frame == 120) {
            rdte_set_traffic_light_manual(sim, light, -1 /*clear: program runs*/);
        }
    }
    expect(rdte_time(sim) > 190.0, "consumer advanced simulation time");
    expect(sawBrake || sawIndicator, "consumer observed braking-light and/or indicator state");
    expect(headingOk, "consumer heading stays eastbound (render orientation sane)");
    expect(rdte_agent_state_ext(sim, 999999, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr) == 0,
           "finished/unknown id reports not-active (adapter cleanup path)");
    std::printf("    active=%d finished=%llu carLane=%d carSpeed=%.1f km/h\n", rdte_active_agent_count(sim),
                static_cast<unsigned long long>(rdte_finished_count(sim)), carState.lane, carState.speedKmh);
    rdte_destroy(sim);
    rdte_destroy(nullptr);
    std::printf("rdte_godot_consumer: %s\n", failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}
