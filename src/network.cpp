#include "rdte/network.hpp"
#include <algorithm>
#include <cmath>
#include <set>

namespace rdte {

std::vector<std::string> Network::validate() const {
    std::vector<std::string> errors;
    std::set<std::string> laneIds, nodeIds;
    for (auto& n : nodes_) if (!nodeIds.insert(n.id).second) errors.push_back("duplicate node id: " + n.id);
    for (std::size_t i = 0; i < lanes_.size(); ++i) {
        const Lane& l = lanes_[i];
        if (!laneIds.insert(l.id).second) errors.push_back("duplicate lane id: " + l.id);
        if (l.length <= 0) errors.push_back("lane " + l.id + " has non-positive length");
        if (!l.centreline.points().empty() && l.centreline.length() > 0) {
            double diff = std::fabs(l.centreline.length() - l.length);
            if (diff > std::max(0.5, 0.01 * l.length))
                errors.push_back("lane " + l.id + " length mismatch centreline vs length");
            // Note: lane endpoints are offset from link nodes by design (lane centreline vs
            // link design line), so node proximity is intentionally not validated.
        }
        auto checkLaneRef = [&](LaneId ref, const char* what) {
            if (ref < 0 || ref >= static_cast<LaneId>(lanes_.size())) errors.push_back("lane " + l.id + " " + what + " ref invalid");
        };
        for (auto s : l.successors) checkLaneRef(s, "successor");
        for (auto p : l.predecessors) checkLaneRef(p, "predecessor");
        for (auto s : l.leftNeighbours) checkLaneRef(s, "leftNeighbour");
        for (auto s : l.rightNeighbours) checkLaneRef(s, "rightNeighbour");
        // neighbour symmetry (only when both lanes define lists)
        for (auto nb : l.leftNeighbours) {
            if (nb < 0 || nb >= static_cast<LaneId>(lanes_.size())) continue;
            const Lane& other = lanes_[nb];
            if (std::find(other.rightNeighbours.begin(), other.rightNeighbours.end(),
                          static_cast<LaneId>(i)) == other.rightNeighbours.end() && !other.rightNeighbours.empty())
                errors.push_back("lane " + l.id + " left neighbour " + other.id + " lacks reciprocal right neighbour");
        }
        for (auto nb : l.rightNeighbours) {
            if (nb < 0 || nb >= static_cast<LaneId>(lanes_.size())) continue;
            const Lane& other = lanes_[nb];
            if (std::find(other.leftNeighbours.begin(), other.leftNeighbours.end(),
                          static_cast<LaneId>(i)) == other.leftNeighbours.end() && !other.leftNeighbours.empty())
                errors.push_back("lane " + l.id + " right neighbour " + other.id + " lacks reciprocal left neighbour");
        }
    }
    for (auto& c : conflicts_) {
        if (!lane(c.laneA) || !lane(c.laneB)) { errors.push_back("conflict " + c.id + " lane ref invalid"); continue; }
        if (c.sA < -1e-6 || c.sA > lane(c.laneA)->length + 1e-6) errors.push_back("conflict " + c.id + " sA out of range");
        if (c.sB < -1e-6 || c.sB > lane(c.laneB)->length + 1e-6) errors.push_back("conflict " + c.id + " sB out of range");
    }
    return errors;
}

} // namespace rdte
