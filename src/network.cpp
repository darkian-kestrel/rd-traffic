#include "rdte/network.hpp"
#include "rdte/network_import.hpp"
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

int generateConflicts(Network& net, const std::string& idPrefix) {
    const auto& lanes = net.lanes();
    const int n = static_cast<int>(lanes.size());
    // Arc-length start of each centreline segment, per lane.
    std::vector<std::vector<double>> segStarts(n);
    for (int i = 0; i < n; ++i) {
        double acc = 0.0;
        segStarts[i].push_back(0.0);
        auto& pts = lanes[i].centreline.points();
        for (std::size_t k = 1; k < pts.size(); ++k) {
            acc += (pts[k] - pts[k - 1]).length();
            segStarts[i].push_back(acc);
        }
    }
    auto isNeighbour = [&](int a, int b) {
        const Lane& la = lanes[a];
        return std::find(la.leftNeighbours.begin(), la.leftNeighbours.end(), b) != la.leftNeighbours.end() ||
               std::find(la.rightNeighbours.begin(), la.rightNeighbours.end(), b) != la.rightNeighbours.end();
    };
    auto isSuccessor = [&](int from, int to) {
        const Lane& l = lanes[from];
        return std::find(l.successors.begin(), l.successors.end(), to) != l.successors.end();
    };
    const double tol = 0.05;
    int added = 0;
    int idx = 0;
    for (int a = 0; a < n; ++a) {
        for (int b = a + 1; b < n; ++b) {
            if (isNeighbour(a, b)) continue;
            const Lane& la = lanes[a];
            const Lane& lb = lanes[b];
            auto& pa = la.centreline.points();
            auto& pb = lb.centreline.points();
            if (pa.size() < 2 || pb.size() < 2) continue;
            bool found = false;
            for (std::size_t ia = 0; ia + 1 < pa.size() && !found; ++ia) {
                for (std::size_t ib = 0; ib + 1 < pb.size() && !found; ++ib) {
                    double t = 0, u = 0;
                    if (!segmentIntersection(pa[ia], pa[ia + 1], pb[ib], pb[ib + 1], t, u)) continue;
                    double sA = segStarts[a][ia] + t * (segStarts[a][ia + 1] - segStarts[a][ia]);
                    double sB = segStarts[b][ib] + u * (segStarts[b][ib + 1] - segStarts[b][ib]);
                    bool aEndBStart = std::fabs(sA - la.length) < tol && std::fabs(sB) < tol;
                    bool bEndAStart = std::fabs(sB - lb.length) < tol && std::fabs(sA) < tol;
                    // Normal successor continuation: not a conflict.
                    if (aEndBStart && isSuccessor(a, b)) continue;
                    if (bEndAStart && isSuccessor(b, a)) continue;
                    // Deduplicate against existing conflicts for this pair.
                    bool dup = false;
                    for (auto& c : net.conflicts()) {
                        if (c.laneA == a && c.laneB == b && std::fabs(c.sA - sA) < 0.1 && std::fabs(c.sB - sB) < 0.1) dup = true;
                        if (c.laneA == b && c.laneB == a && std::fabs(c.sA - sB) < 0.1 && std::fabs(c.sB - sA) < 0.1) dup = true;
                    }
                    if (dup) { found = true; break; }
                    Conflict c;
                    c.id = idPrefix + ".conflict" + std::to_string(idx++);
                    c.laneA = a; c.sA = sA;
                    c.laneB = b; c.sB = sB;
                    bool sharedStart = std::fabs(sA) < tol && std::fabs(sB) < tol;
                    bool sharedEnd = std::fabs(sA - la.length) < tol && std::fabs(sB - lb.length) < tol;
                    if (sharedStart && !sharedEnd) {
                        c.type = ConflictType::Split;
                        c.priorityA = c.priorityB = ConflictPriority::Split;
                    } else {
                        c.type = sharedEnd ? ConflictType::Merge : ConflictType::Crossing;
                        defaultConflictPriorities(net.handedness(), la.linkPriority, lb.linkPriority,
                                                  la.headingAt(sA), lb.headingAt(sB), c.priorityA, c.priorityB);
                    }
                    net.addConflict(c);
                    added++;
                    found = true;
                }
            }
        }
    }
    return added;
}

} // namespace rdte
