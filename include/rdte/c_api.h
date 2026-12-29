#pragma once
// Narrow, stable C ABI boundary for future bindings (e.g. a Godot GDExtension
// adapter). The C++ API is richer; this layer intentionally exposes only what
// an external host needs to build a straight-lane network, spawn agents,
// step deterministically and read agent state. All functions are null-safe
// where a sim pointer is taken. String ownership: ids are copied.
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#else
#include <stdbool.h>
#endif

typedef struct rdte_sim rdte_sim;

// handedness: 0 = right-hand traffic, 1 = left-hand traffic. dt in seconds (>0 required)
// Returns NULL on invalid arguments.
rdte_sim* rdte_create(double dt, int handedness);
void rdte_destroy(rdte_sim* sim);
const char* rdte_version(void);
double rdte_time(const rdte_sim* sim);

// Adds a straight lane from (x1,y1) to (x2,y2). speedLimitKmh <= 0 means no limit.
// classMask uses bit (1<<class) with class: 0 Car,1 Bus,2 Truck,3 Motorcycle,4 Bicycle,5 Pedestrian.
// Returns lane index (>=0) or -1 on error.
int rdte_add_straight_lane(rdte_sim* sim, const char* id, double x1, double y1, double x2, double y2,
                           double width, double speedLimitKmh, uint32_t classMask);
int rdte_lane_successor(rdte_sim* sim, int fromLane, int toLane);
int rdte_lane_left_neighbour(rdte_sim* sim, int lane, int neighbour);
int rdte_lane_right_neighbour(rdte_sim* sim, int lane, int neighbour);

// Spawns an agent of class `gtuClass` (0..5) with preset characteristics on `lane`
// at front-bumper position s (metres) travelling speedKmh.
// Returns agent id (>0) or -1 on error (invalid lane / overlap / class not allowed).
int64_t rdte_spawn(rdte_sim* sim, int lane, double s, double speedKmh, int gtuClass);

void rdte_step(rdte_sim* sim, int64_t steps);
int rdte_active_agent_count(const rdte_sim* sim);
uint64_t rdte_finished_count(const rdte_sim* sim);

// Queries agent state by index into the active agent list (0..count-1).
// Any out pointer may be NULL. Returns 1 on success, 0 if index invalid.
int rdte_agent_state(const rdte_sim* sim, int index, double* outS, double* outSpeedKmh,
                     int* outLane, double* outWorldX, double* outWorldY);

#ifdef __cplusplus
}
#endif
