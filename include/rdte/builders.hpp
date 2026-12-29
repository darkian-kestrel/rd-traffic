#pragma once
#include "network.hpp"
#include "traffic_control.hpp"
#include <array>
#include <map>
#include <tuple>
#include <optional>
#include <string>
#include <vector>

namespace rdte {

NodeId getOrCreateNode(Network& net, const std::string& id, Vec2 pos);
LaneId addLaneWithPoints(Network& net, const std::string& id, NodeId start, NodeId end,
                         std::vector<Vec2> centreline, double width, double lateralOffset,
                         LaneKind kind, std::optional<Speed> speedLimit, uint32_t allowedClasses,
                         LinkPriority linkPriority = LinkPriority::None, bool speedEnforced = false);

// Set left/right neighbours from lanes sorted by lateralOffset DESCENDING
// (most-left first). Sets reciprocal links. Adjacent = next in list.
void setParallelNeighbours(Network& net, const std::vector<LaneId>& lanesByOffsetDesc);

struct TwoWayRoadResult {
    NodeId nodeA = kNoNode, nodeB = kNoNode;
    std::vector<LaneId> aToB; // in lateralOffset descending order (leftmost first w.r.t. travel)
    std::vector<LaneId> bToA;
};

// Two-way road from A to B. Lane placement (which physical side each direction
// uses) is derived from net.handedness(): right-hand traffic puts A->B lanes
// on the right of the centreline, left-hand traffic on the left. Geometry is
// never mirrored after the fact — offsets are computed from handedness directly.
TwoWayRoadResult buildTwoWayRoad(Network& net, const std::string& prefix, Vec2 A, Vec2 B,
                                 int lanesPerDirection = 1, double laneWidth = 3.5,
                                 std::optional<Speed> speedLimit = std::nullopt,
                                 uint32_t allowedClasses = allClassMask());

// Chain of two-way segments through corner points; successors link segment to
// segment lane-by-lane (by position from the slow side).
struct RoadChainResult {
    std::vector<TwoWayRoadResult> segments;
};
RoadChainResult buildTwoWayRoadChain(Network& net, const std::string& prefix,
                                     const std::vector<Vec2>& cornerPoints, int lanesPerDirection = 1,
                                     double laneWidth = 3.5,
                                     std::optional<Speed> speedLimit = std::nullopt,
                                     uint32_t allowedClasses = allClassMask());

struct JunctionOptions {
    double armLength = 90.0;
    double laneWidth = 3.5;
    int lanesPerApproach = 1; // >1: lane-specific movements (slow lane: near turn + straight; fast lane: far turn + straight)
    std::optional<Speed> speedLimit = std::nullopt;
    bool trafficLights = false;
    double greenDuration = 25.0;
    double yellowDuration = 3.0;
    double allRedDuration = 2.0;
    LinkPriority approachPriority = LinkPriority::None;
    // Optional per-arm approach priorities (arms E,N,W,S), overriding approachPriority.
    // E.g. a priority road: EW arms Priority, NS arms Yield.
    std::optional<std::array<LinkPriority, 4>> approachPriorities;
    uint32_t allowedClasses = classMask(GtuClass::Car) | classMask(GtuClass::Bus) | classMask(GtuClass::Truck) |
                               classMask(GtuClass::Motorcycle) | classMask(GtuClass::Bicycle);
    bool turns = true; // include turning connectors (straight always included)
};

struct JunctionResult {
    NodeId centreNode = kNoNode;
    // arms indexed 0=E,1=N,2=W,3=S (outbound direction)
    std::array<NodeId, 4> armNodes{kNoNode, kNoNode, kNoNode, kNoNode};
    std::array<LaneId, 4> approach{kNoLane, kNoLane, kNoLane, kNoLane}; // inbound slow lanes (lane index 0)
    std::array<LaneId, 4> exit{kNoLane, kNoLane, kNoLane, kNoLane};      // outbound slow lanes (lane index 0)
    // All approach/exit lanes indexed [arm][laneIdxFromSlowSide]
    std::vector<LaneId> approachByLane[4];
    std::vector<LaneId> exitByLane[4];
    // connectors[fromArm][toArm] for the slow lane (lane index 0); authoritative
    // per-lane map keyed by (fromArm, laneIdxFromSlowSide, toArm):
    LaneId connector[4][4];
    std::map<std::tuple<int, int, int>, LaneId> connectorByLane;
    std::vector<TrafficLight> trafficLights;
    JunctionResult() {
        for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) connector[i][j] = kNoLane;
    }
};

// Four-way junction with one approach and one exit lane per arm, per-movement
// connector lanes through the junction box (straight polylines or quadratic
// Bezier turns), and conflicts auto-detected from connector intersections:
// crossing conflicts get handedness-aware default priorities, merges give
// priority to straight movements, splits are marked Split.
JunctionResult buildFourWayJunction(Network& net, const std::string& prefix, Vec2 centre,
                                    const JunctionOptions& opt = JunctionOptions{});

struct RoundaboutOptions {
    double armLength = 150.0;
    double radius = 14.0;      // circulating lane centreline radius
    double laneWidth = 3.5;
    std::optional<Speed> speedLimit = std::nullopt;
    uint32_t allowedClasses = classMask(GtuClass::Car) | classMask(GtuClass::Bus) | classMask(GtuClass::Truck) |
                               classMask(GtuClass::Motorcycle) | classMask(GtuClass::Bicycle);
    LinkPriority approachPriority = LinkPriority::Yield;
};

struct RoundaboutResult {
    NodeId centreNode = kNoNode;
    std::array<NodeId, 4> armNodes{kNoNode, kNoNode, kNoNode, kNoNode};
    std::array<LaneId, 4> approach{kNoLane, kNoLane, kNoLane, kNoLane}; // inbound (entry) lanes
    std::array<LaneId, 4> exit{kNoLane, kNoLane, kNoLane, kNoLane};      // outbound lanes
    std::array<LaneId, 4> entryConnector{kNoLane, kNoLane, kNoLane, kNoLane};
    std::array<LaneId, 4> exitConnector{kNoLane, kNoLane, kNoLane, kNoLane};
    // circulating arcs indexed by the arm index at whose merge point the arc starts
    std::array<LaneId, 4> arc{kNoLane, kNoLane, kNoLane, kNoLane};
    // short circulating segments in front of each arm (diverge_i -> merge_i)
    std::array<LaneId, 4> armArc{kNoLane, kNoLane, kNoLane, kNoLane};
};

// Roundabout: four arms, a circulating carriageway split into four arc lanes,
// entry connectors that merge into the circle (entry Yield, circulating
// Priority) and exit connectors that diverge out. Circulation direction
// follows handedness: counter-clockwise for right-hand traffic, clockwise
// for left-hand traffic (Zimbabwe-style). Arms indexed 0=E,1=N,2=W,3=S.
RoundaboutResult buildRoundabout(Network& net, const std::string& prefix, Vec2 centre,
                                 const RoundaboutOptions& opt = RoundaboutOptions{});

// Pedestrian crossing: creates a pedestrian lane from `from` to `to` crossing
// `vehicleLane` at its longitudinal position `vehicleS`, and registers a
// PedestrianCrossing conflict there (vehicle Yield/Stop, pedestrian Priority).
// Returns the pedestrian lane id.
LaneId addPedestrianCrossing(Network& net, const std::string& id, LaneId vehicleLane, double vehicleS,
                             Vec2 from, Vec2 to, double width = 2.5,
                             ConflictPriority vehiclePriority = ConflictPriority::Yield,
                             bool allowBicycles = false);

} // namespace rdte
