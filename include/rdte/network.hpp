#pragma once
#include "geometry.hpp"
#include "driver_params.hpp"
#include "units.hpp"
#include <algorithm>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace rdte {

using NodeId = int32_t;
using LaneId = int32_t;
inline constexpr LaneId kNoLane = -1;
inline constexpr NodeId kNoNode = -1;

// Traffic handedness is a first-class network configuration. It never changes
// geometry: it changes which side is the slow lane, which side overtaking
// happens on, and the uncontrolled-intersection priority rule
// (priority-to-the-right in right-hand traffic, mirrored in left-hand traffic).
enum class Handedness { Right, Left };
inline const char* handednessName(Handedness h) { return h == Handedness::Left ? "Left" : "Right"; }

enum class LateralDirection { Left, Right };
inline LateralDirection opposite(LateralDirection d) {
    return d == LateralDirection::Left ? LateralDirection::Right : LateralDirection::Left;
}
// Slow-lane side: usually the handedness side (drive on the left => slow lane leftmost).
inline LateralDirection slowSide(Handedness h) {
    return h == Handedness::Left ? LateralDirection::Left : LateralDirection::Right;
}
inline LateralDirection overtakingSide(Handedness h) { return opposite(slowSide(h)); }

enum class LaneKind { Road, BusLane, BicyclePath, Footpath, Shoulder, Connector };
// Link priority for conflict resolution (mirrors OTS CrossSectionLink.Priority).
enum class LinkPriority { Priority, None, Yield, Stop, AllStop, BusStop };
enum class ConflictType { Crossing, Merge, Split, PedestrianCrossing };
enum class ConflictPriority { Priority, Yield, Stop, AllStop, Split };
inline bool isPriority(ConflictPriority p) { return p == ConflictPriority::Priority; }

struct Node {
    std::string id;
    Vec2 position{};
    double heading = 0.0;
};

struct Conflict {
    LaneId laneA = kNoLane;
    double sA = 0.0; // longitudinal position of conflict point along laneA centreline
    LaneId laneB = kNoLane;
    double sB = 0.0;
    ConflictType type = ConflictType::Crossing;
    ConflictPriority priorityA = ConflictPriority::Yield;
    ConflictPriority priorityB = ConflictPriority::Priority;
    std::string id;
};

struct Lane {
    std::string id;
    NodeId startNode = kNoNode;
    NodeId endNode = kNoNode;
    Polyline centreline;      // in direction of travel
    double length = 0.0;      // arc length; if 0 at insertion it is derived from centreline
    double width = 0.0;
    double lateralOffset = 0.0; // signed offset of centreline from link design line, + = left of travel
    LaneKind kind = LaneKind::Road;
    LinkPriority linkPriority = LinkPriority::None;
    uint32_t allowedClasses = allClassMask();
    // Speed limit applicable to all classes on this lane (optional).
    std::optional<Speed> speedLimit;
    bool speedLimitEnforced = false;
    // Optional per-class speed limits on this lane (override the general limit
    // for matching classes; mirrors OTS LaneSpeedLimits per GTU type).
    std::map<GtuClass, Speed> speedLimitsByClass;
    std::vector<LaneId> successors;
    std::vector<LaneId> predecessors;
    // Physical neighbours on the same link, ordered by lateralOffset.
    std::vector<LaneId> leftNeighbours;  // more positive offset, adjacent first
    std::vector<LaneId> rightNeighbours; // more negative offset, adjacent first
    // Legal lane-change permeability to the adjacent lane on each side (stripe).
    // If no adjacent lane exists the flag is meaningless.
    bool canChangeLeft = true;
    bool canChangeRight = true;

    [[nodiscard]] bool allows(GtuClass c) const { return (allowedClasses & classMask(c)) != 0; }
    [[nodiscard]] Vec2 pointAt(double s, double headingOutUnused = 0.0) const {
        (void)headingOutUnused;
        return centreline.pointAt(s);
    }
    [[nodiscard]] double headingAt(double s) const { return centreline.headingAt(s); }
    [[nodiscard]] Vec2 startPoint() const { return centreline.points().empty() ? Vec2{} : centreline.points().front(); }
    [[nodiscard]] Vec2 endPoint() const { return centreline.points().empty() ? Vec2{} : centreline.points().back(); }
};

class Network {
public:
    explicit Network(std::string name = "network", Handedness handedness = Handedness::Right)
        : name_(std::move(name)), handedness_(handedness) {}

    [[nodiscard]] const std::string& name() const { return name_; }
    [[nodiscard]] Handedness handedness() const { return handedness_; }
    void setHandedness(Handedness h) { handedness_ = h; }

    NodeId addNode(std::string id, Vec2 position, double heading = 0.0) {
        nodes_.push_back(Node{std::move(id), position, heading});
        return static_cast<NodeId>(nodes_.size() - 1);
    }
    [[nodiscard]] const Node* findNode(const std::string& id) const {
        for (auto& n : nodes_) if (n.id == id) return &n;
        return nullptr;
    }
    [[nodiscard]] NodeId nodeId(const std::string& id) const {
        auto* n = findNode(id);
        return n ? static_cast<NodeId>(n - nodes_.data()) : kNoNode;
    }

    LaneId addLane(Lane lane) {
        if (lane.length <= 0) lane.length = lane.centreline.length();
        lanes_.push_back(std::move(lane));
        return static_cast<LaneId>(lanes_.size() - 1);
    }
    [[nodiscard]] const Lane* findLane(const std::string& id) const {
        for (auto& l : lanes_) if (l.id == id) return &l;
        return nullptr;
    }
    [[nodiscard]] LaneId laneId(const std::string& id) const {
        auto* l = findLane(id);
        return l ? static_cast<LaneId>(l - lanes_.data()) : kNoLane;
    }
    Lane* lane(LaneId id) { return (id >= 0 && id < static_cast<LaneId>(lanes_.size())) ? &lanes_[id] : nullptr; }
    const Lane* lane(LaneId id) const {
        return (id >= 0 && id < static_cast<LaneId>(lanes_.size())) ? &lanes_[id] : nullptr;
    }
    [[nodiscard]] const std::vector<Lane>& lanes() const { return lanes_; }
    [[nodiscard]] const std::vector<Node>& nodes() const { return nodes_; }
    [[nodiscard]] std::size_t laneCount() const { return lanes_.size(); }

    bool addSuccessor(LaneId from, LaneId to) {
        auto* f = lane(from); auto* t = lane(to);
        if (!f || !t) return false;
        if (std::find(f->successors.begin(), f->successors.end(), to) == f->successors.end())
            f->successors.push_back(to);
        if (std::find(t->predecessors.begin(), t->predecessors.end(), from) == t->predecessors.end())
            t->predecessors.push_back(from);
        return true;
    }
    void addConflict(Conflict c) { conflicts_.push_back(std::move(c)); }
    [[nodiscard]] const std::vector<Conflict>& conflicts() const { return conflicts_; }

    // Neighbours for a direction, respecting handedness only via slowSide queries elsewhere.
    [[nodiscard]] const std::vector<LaneId>& neighbours(LaneId id, LateralDirection dir) const {
        static const std::vector<LaneId> empty;
        auto* l = lane(id);
        if (!l) return empty;
        return dir == LateralDirection::Left ? l->leftNeighbours : l->rightNeighbours;
    }
    // Is `lane` on the slow side outermost (no legal neighbour toward slowSide)?
    [[nodiscard]] bool isSlowLane(LaneId id) const {
        auto* l = lane(id);
        if (!l) return false;
        auto dir = slowSide(handedness_);
        auto& neigh = neighbours(id, dir);
        if (neigh.empty()) return true;
        bool canChange = (dir == LateralDirection::Left) ? l->canChangeLeft : l->canChangeRight;
        return !canChange;
    }
    // Index from the slow side: 0 = slow lane, 1 = next lane toward overtaking side, ...
    [[nodiscard]] int lanesFromSlowSide(LaneId id) const {
        int idx = 0;
        LaneId cur = id;
        auto dir = slowSide(handedness_);
        // walk toward slow side counting legal neighbours; bounded to avoid cycles
        for (int guard = 0; guard < 64; ++guard) {
            auto* l = lane(cur);
            if (!l) break;
            auto& neigh = neighbours(cur, dir);
            if (neigh.empty()) break;
            bool canChange = (dir == LateralDirection::Left) ? l->canChangeLeft : l->canChangeRight;
            if (!canChange) break;
            cur = neigh.front();
            ++idx;
        }
        return idx;
    }

    [[nodiscard]] std::vector<std::string> validate() const;

private:
    std::string name_;
    Handedness handedness_ = Handedness::Right;
    std::vector<Node> nodes_;
    std::vector<Lane> lanes_;
    std::vector<Conflict> conflicts_;
};

// Default conflict priority (mirrors OTS DefaultConflictRule.getConflictRules)
// with handedness applied: in right-hand traffic the vehicle coming from the
// right has priority; in left-hand traffic it is mirrored to coming from the left.
// headingA/headingB are travel headings at the conflict points.
inline void defaultConflictPriorities(Handedness handedness, LinkPriority prioA, LinkPriority prioB,
                                      double headingA, double headingB,
                                      ConflictPriority& outA, ConflictPriority& outB) {
    auto yieldOrStop = [](LinkPriority p) {
        return p == LinkPriority::Stop ? ConflictPriority::Stop : ConflictPriority::Yield;
    };
    if (prioA == LinkPriority::AllStop && prioB == LinkPriority::AllStop) {
        outA = outB = ConflictPriority::AllStop;
        return;
    }
    // vehicle 2 comes from the right of vehicle 1 iff diff>0 (OTS convention, CCW headings)
    double diff = angleDifference(headingB, headingA);
    bool twoFromPrioritySide = (handedness == Handedness::Right) ? (diff > 0.0) : (diff < 0.0);
    if (prioA == prioB || (prioA == LinkPriority::Yield && prioB == LinkPriority::Stop) ||
        (prioB == LinkPriority::Yield && prioA == LinkPriority::Stop)) {
        if (twoFromPrioritySide) {
            outA = yieldOrStop(prioA); outB = ConflictPriority::Priority;
        } else {
            outA = ConflictPriority::Priority; outB = yieldOrStop(prioB);
        }
        return;
    }
    auto isRoadPriority = [](LinkPriority p) { return p == LinkPriority::Priority || p == LinkPriority::None; };
    auto isYieldLike = [](LinkPriority p) {
        return p == LinkPriority::None || p == LinkPriority::Yield || p == LinkPriority::Stop;
    };
    if (isRoadPriority(prioA) && isYieldLike(prioB)) {
        outA = ConflictPriority::Priority; outB = yieldOrStop(prioB);
        return;
    }
    if (isRoadPriority(prioB) && isYieldLike(prioA)) {
        outA = yieldOrStop(prioA); outB = ConflictPriority::Priority;
        return;
    }
    outA = outB = ConflictPriority::Yield;
}

} // namespace rdte
