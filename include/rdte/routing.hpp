#pragma once
#include "network.hpp"
#include <queue>
#include <vector>
#include <functional>

namespace rdte {

// Dijkstra routing over the lane graph. Edges:
//  - successor lane: cost = successor length (driving on into it)
//  - adjacent (left/right neighbour, legally changeable) lane: cost = penalty
//    (a lane change is not free, and must be initiated before the lane ends)
// The returned route is an inclusive lane sequence from start to target.
// Returns empty if unreachable.
inline std::vector<LaneId> findRoute(const Network& net, LaneId start, LaneId target, GtuClass cls,
                                     double laneChangePenalty = 25.0) {
    if (!net.lane(start) || !net.lane(target)) return {};
    if (start == target) return {start};
    const std::size_t n = net.lanes().size();
    std::vector<double> dist(n, std::numeric_limits<double>::infinity());
    std::vector<LaneId> prev(n, kNoLane);
    using NodeDist = std::pair<double, LaneId>;
    std::priority_queue<NodeDist, std::vector<NodeDist>, std::greater<NodeDist>> pq;
    dist[start] = 0;
    pq.push({0.0, start});
    while (!pq.empty()) {
        auto [d, u] = pq.top(); pq.pop();
        if (d > dist[u] + 1e-12) continue;
        if (u == target) break;
        const Lane* lu = net.lane(u);
        if (!lu) continue;
        auto relax = [&](LaneId v, double cost) {
            const Lane* lv = net.lane(v);
            if (!lv || !lv->allows(cls)) return;
            double nd = d + cost;
            if (nd < dist[v] - 1e-12) { dist[v] = nd; prev[v] = u; pq.push({nd, v}); }
        };
        for (auto v : lu->successors) {
            const Lane* lv = net.lane(v);
            if (lv) relax(v, lv->length);
        }
        if (lu->canChangeLeft) for (auto v : lu->leftNeighbours) relax(v, laneChangePenalty);
        if (lu->canChangeRight) for (auto v : lu->rightNeighbours) relax(v, laneChangePenalty);
    }
    if (!std::isfinite(dist[target])) return {};
    std::vector<LaneId> route;
    for (LaneId cur = target; cur != kNoLane; cur = prev[cur]) {
        route.push_back(cur);
        if (cur == start) break;
    }
    std::reverse(route.begin(), route.end());
    if (route.empty() || route.front() != start) return {};
    return route;
    (void)cls;
}

} // namespace rdte
