#include "rdte/builders.hpp"
#include <algorithm>
#include <cmath>

namespace rdte {

NodeId getOrCreateNode(Network& net, const std::string& id, Vec2 pos) {
    NodeId existing = net.nodeId(id);
    if (existing != kNoNode) return existing;
    return net.addNode(id, pos, 0.0);
}

LaneId addLaneWithPoints(Network& net, const std::string& id, NodeId start, NodeId end,
                         std::vector<Vec2> centreline, double width, double lateralOffset,
                         LaneKind kind, std::optional<Speed> speedLimit, uint32_t allowedClasses,
                         LinkPriority linkPriority, bool speedEnforced) {
    Lane lane;
    lane.id = id;
    lane.startNode = start;
    lane.endNode = end;
    lane.centreline.setPoints(std::move(centreline));
    lane.length = lane.centreline.length();
    lane.width = width;
    lane.lateralOffset = lateralOffset;
    lane.kind = kind;
    lane.speedLimit = speedLimit;
    lane.speedLimitEnforced = speedEnforced;
    lane.allowedClasses = allowedClasses;
    lane.linkPriority = linkPriority;
    return net.addLane(std::move(lane));
}

void setParallelNeighbours(Network& net, const std::vector<LaneId>& lanesByOffsetDesc) {
    for (std::size_t i = 0; i < lanesByOffsetDesc.size(); ++i) {
        Lane* lane = net.lane(lanesByOffsetDesc[i]);
        if (!lane) continue;
        lane->leftNeighbours.clear();
        lane->rightNeighbours.clear();
        // List is descending by lateralOffset: previous entry has larger offset (to the left),
        // next entry has smaller offset (to the right).
        if (i > 0) lane->leftNeighbours = {lanesByOffsetDesc[i - 1]};
        if (i + 1 < lanesByOffsetDesc.size()) lane->rightNeighbours = {lanesByOffsetDesc[i + 1]};
    }
}

TwoWayRoadResult buildTwoWayRoad(Network& net, const std::string& prefix, Vec2 A, Vec2 B,
                                 int lanesPerDirection, double laneWidth,
                                 std::optional<Speed> speedLimit, uint32_t allowedClasses) {
    TwoWayRoadResult result;
    result.nodeA = getOrCreateNode(net, prefix + ".nodeA", A);
    result.nodeB = getOrCreateNode(net, prefix + ".nodeB", B);
    Vec2 dirAB = (B - A).normalized();
    double handSign = (net.handedness() == Handedness::Left) ? 1.0 : -1.0; // side of travel lanes from centreline, in travel-left coordinates

    auto buildDirection = [&](const std::string& suffix, Vec2 from, Vec2 to, NodeId nFrom, NodeId nTo,
                              Vec2 travelDir, int idxBase) {
        std::vector<LaneId> lanes;
        Vec2 leftN = travelDir.leftNormal();
        // centre offsets from road centreline, innermost first, in travel-left coordinates:
        // offset_k = handSign * (laneWidth/2 + k*laneWidth). Descending order for neighbours:
        // leftmost (largest lateralOffset) first.
        std::vector<std::pair<double, LaneId>> byOffset;
        for (int k = 0; k < lanesPerDirection; ++k) {
            double centreOffset = handSign * (laneWidth * 0.5 + k * laneWidth);
            Vec2 p1 = from + leftN * centreOffset;
            Vec2 p2 = to + leftN * centreOffset;
            std::string id = prefix + suffix + ".lane" + std::to_string(k);
            LaneId lane = addLaneWithPoints(net, id, nFrom, nTo, {p1, p2}, laneWidth, centreOffset,
                                            LaneKind::Road, speedLimit, allowedClasses);
            byOffset.push_back({centreOffset, lane});
            (void)idxBase;
        }
        std::sort(byOffset.begin(), byOffset.end(),
                  [](auto& x, auto& y) { return x.first > y.first; });
        std::vector<LaneId> ordered;
        for (auto& pr : byOffset) ordered.push_back(pr.second);
        setParallelNeighbours(net, ordered);
        return ordered;
    };

    result.aToB = buildDirection(prefix.empty() ? "AB" : ".AB", A, B, result.nodeA, result.nodeB, dirAB, 0);
    result.bToA = buildDirection(prefix.empty() ? "BA" : ".BA", B, A, result.nodeB, result.nodeA, dirAB * -1.0, 0);
    return result;
}

RoadChainResult buildTwoWayRoadChain(Network& net, const std::string& prefix,
                                     const std::vector<Vec2>& cornerPoints, int lanesPerDirection,
                                     double laneWidth, std::optional<Speed> speedLimit, uint32_t allowedClasses) {
    RoadChainResult chain;
    for (std::size_t i = 0; i + 1 < cornerPoints.size(); ++i) {
        std::string segPrefix = prefix + ".seg" + std::to_string(i);
        auto seg = buildTwoWayRoad(net, segPrefix, cornerPoints[i], cornerPoints[i + 1],
                                   lanesPerDirection, laneWidth, speedLimit, allowedClasses);
        if (!chain.segments.empty()) {
            auto& prev = chain.segments.back();
            std::size_t m = std::min(prev.aToB.size(), seg.aToB.size());
            for (std::size_t k = 0; k < m; ++k) net.addSuccessor(prev.aToB[k], seg.aToB[k]);
            std::size_t m2 = std::min(prev.bToA.size(), seg.bToA.size());
            for (std::size_t k = 0; k < m2; ++k) net.addSuccessor(seg.bToA[k], prev.bToA[k]);
        }
        chain.segments.push_back(std::move(seg));
    }
    return chain;
}

namespace {
Vec2 bezierPoint(Vec2 p0, Vec2 c, Vec2 p2, double t) {
    double u = 1.0 - t;
    return p0 * (u * u) + c * (2.0 * u * t) + p2 * (t * t);
}
} // namespace

JunctionResult buildFourWayJunction(Network& net, const std::string& prefix, Vec2 centre, const JunctionOptions& opt) {
    JunctionResult result;
    const int nLanes = std::max(1, opt.lanesPerApproach);
    const double boxHalf = opt.laneWidth * 1.3;
    const double handSign = (net.handedness() == Handedness::Left) ? 1.0 : -1.0;
    auto approachPrio = [&](int arm) {
        return opt.approachPriorities ? (*opt.approachPriorities)[arm] : opt.approachPriority;
    };
    Vec2 outbound[4] = {Vec2{1, 0}, Vec2{0, 1}, Vec2{-1, 0}, Vec2{0, -1}}; // E N W S
    result.centreNode = getOrCreateNode(net, prefix + ".centre", centre);

    // Lane index k is counted from the slow side (0 = slow lane). Its centre offset
    // magnitude grows toward the slow side: mag(k) = w/2 + (n-1-k)*w.
    auto offsetMag = [&](int k) { return opt.laneWidth * 0.5 + (nLanes - 1 - k) * opt.laneWidth; };

    struct ArmGeomLane {
        Vec2 inboundOffsetVec, outboundOffsetVec;
        Vec2 approachStart, approachEnd, exitStart, exitEnd;
    };
    std::vector<ArmGeomLane> arms[4];
    for (int i = 0; i < 4; ++i) {
        Vec2 o = outbound[i];
        Vec2 inboundDir = o * -1.0;
        result.armNodes[i] = getOrCreateNode(net, prefix + ".arm" + std::to_string(i),
                                             centre + o * opt.armLength);
        for (int k = 0; k < nLanes; ++k) {
            ArmGeomLane g;
            g.inboundOffsetVec = inboundDir.leftNormal() * (handSign * offsetMag(k));
            g.outboundOffsetVec = o.leftNormal() * (handSign * offsetMag(k));
            g.approachStart = centre + g.inboundOffsetVec + o * opt.armLength;
            g.approachEnd = centre + g.inboundOffsetVec + o * boxHalf;
            g.exitStart = centre + g.outboundOffsetVec + o * boxHalf;
            g.exitEnd = centre + g.outboundOffsetVec + o * opt.armLength;
            arms[i].push_back(g);
        }
    }
    // approach and exit lanes (with parallel neighbours per arm)
    for (int i = 0; i < 4; ++i) {
        std::vector<LaneId> approachLanes, exitLanes;
        for (int k = 0; k < nLanes; ++k) {
            double latOff = handSign * offsetMag(k);
            LaneId app = addLaneWithPoints(
                net, prefix + ".approach" + std::to_string(i) + (nLanes > 1 ? ".lane" + std::to_string(k) : ""),
                result.armNodes[i], result.centreNode,
                {arms[i][k].approachStart, arms[i][k].approachEnd}, opt.laneWidth, latOff,
                LaneKind::Road, opt.speedLimit, opt.allowedClasses, approachPrio(i));
            LaneId ex = addLaneWithPoints(
                net, prefix + ".exit" + std::to_string(i) + (nLanes > 1 ? ".lane" + std::to_string(k) : ""),
                result.centreNode, result.armNodes[i],
                {arms[i][k].exitStart, arms[i][k].exitEnd}, opt.laneWidth, latOff,
                LaneKind::Road, opt.speedLimit, opt.allowedClasses, LinkPriority::Priority);
            approachLanes.push_back(app);
            exitLanes.push_back(ex);
        }
        auto byOffsetDesc = [&](std::vector<LaneId> ids) {
            std::sort(ids.begin(), ids.end(), [&](LaneId a, LaneId b) {
                return net.lane(a)->lateralOffset > net.lane(b)->lateralOffset;
            });
            return ids;
        };
        setParallelNeighbours(net, byOffsetDesc(approachLanes));
        setParallelNeighbours(net, byOffsetDesc(exitLanes));
        result.approachByLane[i] = approachLanes;
        result.exitByLane[i] = exitLanes;
        result.approach[i] = approachLanes[0];
        result.exit[i] = exitLanes[0];
    }
    // connectors per (fromArm, laneIdx, toArm) with lane-specific permitted movements
    struct ConnInfo { LaneId lane; int from; int to; LaneId entryLane; LaneId exitLane; };
    std::vector<ConnInfo> conns;
    LateralDirection slow = slowSide(net.handedness());
    for (int i = 0; i < 4; ++i) {
        for (int k = 0; k < nLanes; ++k) {
            for (int j = 0; j < 4; ++j) {
                if (j == i) continue; // no U-turn
                bool straight = (j == (i + 2) % 4);
                if (!straight && !opt.turns) continue;
                if (!straight && nLanes > 1) {
                    Vec2 inboundDir = outbound[i] * -1.0;
                    double cross = inboundDir.cross(outbound[j]); // >0: outbound is to the left of inbound
                    bool leftTurn = cross > 0;
                    bool nearTurn = (slow == LateralDirection::Left) ? leftTurn : !leftTurn;
                    bool permitted = false;
                    if (k == 0 && nearTurn) permitted = true;
                    if (k == nLanes - 1 && !nearTurn) permitted = true;
                    if (!permitted) continue;
                }
                Vec2 start = arms[i][k].approachEnd;
                Vec2 end = arms[j][k].exitStart;
                std::vector<Vec2> pts;
                if (straight) {
                    pts = {start, end};
                } else {
                    Vec2 inboundDir = outbound[i] * -1.0;
                    Vec2 outboundDir = outbound[j];
                    Vec2 d1 = inboundDir, d2 = outboundDir;
                    double denom = d1.cross(d2);
                    Vec2 control;
                    if (std::fabs(denom) < 1e-12) {
                        control = (start + end) * 0.5;
                    } else {
                        double t = (end - start).cross(d2) / denom;
                        control = start + d1 * t;
                    }
                    const int samples = 6;
                    for (int s = 0; s <= samples; ++s)
                        pts.push_back(bezierPoint(start, control, end, static_cast<double>(s) / samples));
                }
                std::string id = prefix + ".conn" + std::to_string(i) +
                                 (nLanes > 1 ? "lane" + std::to_string(k) : "") + "to" + std::to_string(j);
                LaneId lane = addLaneWithPoints(net, id, result.centreNode, result.centreNode, pts,
                                                opt.laneWidth, 0.0, LaneKind::Connector, opt.speedLimit,
                                                opt.allowedClasses, approachPrio(i));
                result.connectorByLane[{i, k, j}] = lane;
                if (k == 0) result.connector[i][j] = lane;
                net.addSuccessor(result.approachByLane[i][k], lane);
                net.addSuccessor(lane, result.exitByLane[j][k]);
                conns.push_back({lane, i, j, result.approachByLane[i][k], result.exitByLane[j][k]});
            }
        }
    }

    // conflicts between connectors
    int conflictIdx = 0;
    for (std::size_t a = 0; a < conns.size(); ++a) {
        for (std::size_t b = a + 1; b < conns.size(); ++b) {
            const Lane* la = net.lane(conns[a].lane);
            const Lane* lb = net.lane(conns[b].lane);
            if (!la || !lb) continue;
            bool sameEntry = conns[a].entryLane == conns[b].entryLane;
            bool sameExit = conns[a].exitLane == conns[b].exitLane;
            auto segStarts = [](const Lane* l) {
                std::vector<double> starts;
                double acc = 0;
                auto& pts = l->centreline.points();
                starts.push_back(0.0);
                for (std::size_t i = 1; i < pts.size(); ++i) {
                    acc += (pts[i] - pts[i - 1]).length();
                    starts.push_back(acc);
                }
                return starts;
            };
            auto startsA = segStarts(la);
            auto startsB = segStarts(lb);
            auto& pa = la->centreline.points();
            auto& pb = lb->centreline.points();
            bool foundCrossing = false;
            for (std::size_t ia = 0; ia + 1 < pa.size() && !foundCrossing; ++ia) {
                for (std::size_t ib = 0; ib + 1 < pb.size(); ++ib) {
                    double t = 0, u = 0;
                    if (!segmentIntersection(pa[ia], pa[ia + 1], pb[ib], pb[ib + 1], t, u)) continue;
                    bool atSharedStart = (ia == 0 && ib == 0 && t < 0.01 && u < 0.01);
                    bool atSharedEnd = (ia + 2 == pa.size() && ib + 2 == pb.size() && t > 0.99 && u > 0.99);
                    if (atSharedStart || atSharedEnd) continue;
                    double segLenA = (pa[ia + 1] - pa[ia]).length();
                    double segLenB = (pb[ib + 1] - pb[ib]).length();
                    double sA = startsA[ia] + t * segLenA;
                    double sB = startsB[ib] + u * segLenB;
                    if (sameExit && (sA > la->length - 2.0 || sB > lb->length - 2.0)) {
                        continue;
                    }
                    Conflict c;
                    c.id = prefix + ".conflict" + std::to_string(conflictIdx++);
                    c.laneA = conns[a].lane; c.sA = sA;
                    c.laneB = conns[b].lane; c.sB = sB;
                    c.type = ConflictType::Crossing;
                    defaultConflictPriorities(net.handedness(), la->linkPriority, lb->linkPriority,
                                              la->headingAt(sA), lb->headingAt(sB), c.priorityA, c.priorityB);
                    net.addConflict(c);
                    foundCrossing = true;
                    break;
                }
            }
            if (!foundCrossing && sameExit) {
                Conflict c;
                c.id = prefix + ".conflict" + std::to_string(conflictIdx++);
                c.laneA = conns[a].lane; c.sA = std::max(0.0, la->length - 1.0);
                c.laneB = conns[b].lane; c.sB = std::max(0.0, lb->length - 1.0);
                c.type = ConflictType::Merge;
                bool aStraight = (conns[a].to == (conns[a].from + 2) % 4);
                bool bStraight = (conns[b].to == (conns[b].from + 2) % 4);
                if (aStraight && !bStraight) {
                    c.priorityA = ConflictPriority::Priority; c.priorityB = ConflictPriority::Yield;
                } else if (bStraight && !aStraight) {
                    c.priorityA = ConflictPriority::Yield; c.priorityB = ConflictPriority::Priority;
                } else {
                    defaultConflictPriorities(net.handedness(), la->linkPriority, lb->linkPriority,
                                              la->headingAt(c.sA), lb->headingAt(c.sB), c.priorityA, c.priorityB);
                }
                net.addConflict(c);
            }
            if (!foundCrossing && sameEntry) {
                Conflict c;
                c.id = prefix + ".conflict" + std::to_string(conflictIdx++);
                c.laneA = conns[a].lane; c.sA = std::min(1.0, la->length * 0.1);
                c.laneB = conns[b].lane; c.sB = std::min(1.0, lb->length * 0.1);
                c.type = ConflictType::Split;
                c.priorityA = c.priorityB = ConflictPriority::Split;
                net.addConflict(c);
            }
        }
    }

    // traffic lights (one per approach lane)
    if (opt.trafficLights) {
        double cycle = 2.0 * (opt.greenDuration + opt.yellowDuration) + 2.0 * opt.allRedDuration;
        double ewRed = cycle - (opt.greenDuration + opt.yellowDuration);
        double nsOffset = opt.greenDuration + opt.yellowDuration + opt.allRedDuration;
        for (int i = 0; i < 4; ++i) {
            for (int k = 0; k < nLanes; ++k) {
                LaneId appLane = result.approachByLane[i][k];
                const Lane* approach = net.lane(appLane);
                TrafficLight light;
                light.id = prefix + ".light" + std::to_string(i) + (nLanes > 1 ? ".lane" + std::to_string(k) : "");
                light.lane = appLane;
                light.s = approach ? std::max(0.0, approach->length - 1.0) : 0.0;
                bool ew = (i == 0 || i == 2);
                light.program = twoPhaseProgram(opt.greenDuration, opt.yellowDuration, ewRed, ew ? 0.0 : nsOffset);
                result.trafficLights.push_back(light);
            }
        }
    }
    return result;
}

} // namespace rdte
