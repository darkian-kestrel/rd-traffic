#include "rdte/builders.hpp"
#include <cmath>

namespace rdte {
namespace {
Vec2 bezierPoint(Vec2 p0, Vec2 c, Vec2 p2, double t) {
    double u = 1.0 - t;
    return p0 * (u * u) + c * (2.0 * u * t) + p2 * (t * t);
}
Vec2 lineIntersection(Vec2 p1, Vec2 d1, Vec2 p2, Vec2 d2) {
    double denom = d1.cross(d2);
    if (std::fabs(denom) < 1e-12) return (p1 + p2) * 0.5;
    double t = (p2 - p1).cross(d2) / denom;
    return p1 + d1 * t;
}
std::vector<Vec2> bezierSamples(Vec2 p0, Vec2 c, Vec2 p2, int n = 6) {
    std::vector<Vec2> pts;
    for (int k = 0; k <= n; ++k) pts.push_back(bezierPoint(p0, c, p2, static_cast<double>(k) / n));
    return pts;
}
} // namespace

RoundaboutResult buildRoundabout(Network& net, const std::string& prefix, Vec2 centre, const RoundaboutOptions& opt) {
    RoundaboutResult result;
    const double handSign = (net.handedness() == Handedness::Left) ? 1.0 : -1.0;
    // Circulation: CCW (+1, angle increasing) for RHT, CW (-1) for LHT.
    const double circSign = (net.handedness() == Handedness::Right) ? 1.0 : -1.0;
    const double R = opt.radius;
    const double dm = 0.35; // merge point angular offset past arm angle [rad]
    const double dd = 0.35; // diverge point angular offset before arm angle [rad]
    const double outside = R + 9.0; // entry/exit connector outer radius along arm

    Vec2 outbound[4] = {Vec2{1, 0}, Vec2{0, 1}, Vec2{-1, 0}, Vec2{0, -1}}; // E N W S
    double theta[4] = {0.0, 1.5707963267948966, 3.141592653589793, -1.5707963267948966};
    result.centreNode = getOrCreateNode(net, prefix + ".centre", centre);

    auto ringPoint = [&](double ang) { return centre + Vec2{std::cos(ang), std::sin(ang)} * R; };
    auto tangentAt = [&](double ang) {
        // unit tangent in circulation direction
        Vec2 radial{std::cos(ang), std::sin(ang)};
        return radial.leftNormal() * circSign;
    };

    struct ArmGeom {
        Vec2 inboundOffsetVec, outboundOffsetVec;
        Vec2 approachStart, approachEnd; // approachEnd = entry connector start
        Vec2 exitStart, exitEnd;         // exitStart = exit connector end
        Vec2 mergePoint, divergePoint;
    };
    ArmGeom arms[4];
    for (int i = 0; i < 4; ++i) {
        Vec2 o = outbound[i];
        Vec2 inboundDir = o * -1.0;
        arms[i].inboundOffsetVec = inboundDir.leftNormal() * (handSign * opt.laneWidth * 0.5);
        arms[i].outboundOffsetVec = o.leftNormal() * (handSign * opt.laneWidth * 0.5);
        arms[i].approachStart = centre + arms[i].inboundOffsetVec + o * opt.armLength;
        arms[i].approachEnd = centre + arms[i].inboundOffsetVec + o * outside;
        arms[i].exitStart = centre + arms[i].outboundOffsetVec + o * outside;
        arms[i].exitEnd = centre + arms[i].outboundOffsetVec + o * opt.armLength;
        arms[i].mergePoint = ringPoint(theta[i] + circSign * dm);
        arms[i].divergePoint = ringPoint(theta[i] - circSign * dd);
        result.armNodes[i] = getOrCreateNode(net, prefix + ".arm" + std::to_string(i), centre + o * opt.armLength);
    }

    // approach and exit lanes
    for (int i = 0; i < 4; ++i) {
        double latOff = handSign * opt.laneWidth * 0.5;
        result.approach[i] = addLaneWithPoints(net, prefix + ".approach" + std::to_string(i),
                                               result.armNodes[i], result.centreNode,
                                               {arms[i].approachStart, arms[i].approachEnd}, opt.laneWidth, latOff,
                                               LaneKind::Road, opt.speedLimit, opt.allowedClasses, opt.approachPriority);
        result.exit[i] = addLaneWithPoints(net, prefix + ".exit" + std::to_string(i), result.centreNode,
                                           result.armNodes[i], {arms[i].exitStart, arms[i].exitEnd}, opt.laneWidth,
                                           latOff, LaneKind::Road, opt.speedLimit, opt.allowedClasses,
                                           LinkPriority::Priority);
    }

    // entry connectors: approachEnd --(bezier)--> mergePoint (tangent to circle)
    for (int i = 0; i < 4; ++i) {
        Vec2 inboundDir = outbound[i] * -1.0;
        Vec2 tangent = tangentAt(theta[i] + circSign * dm);
        Vec2 control = lineIntersection(arms[i].approachEnd, inboundDir, arms[i].mergePoint, tangent);
        auto pts = bezierSamples(arms[i].approachEnd, control, arms[i].mergePoint);
        LaneId lane = addLaneWithPoints(net, prefix + ".entry" + std::to_string(i), result.centreNode,
                                        result.centreNode, pts, opt.laneWidth, 0.0, LaneKind::Connector,
                                        opt.speedLimit, opt.allowedClasses, opt.approachPriority);
        result.entryConnector[i] = lane;
        net.addSuccessor(result.approach[i], lane);
    }
    // exit connectors: divergePoint --(bezier)--> exitStart
    for (int i = 0; i < 4; ++i) {
        Vec2 tangent = tangentAt(theta[i] - circSign * dd);
        Vec2 control = lineIntersection(arms[i].divergePoint, tangent, arms[i].exitStart, outbound[i]);
        auto pts = bezierSamples(arms[i].divergePoint, control, arms[i].exitStart);
        LaneId lane = addLaneWithPoints(net, prefix + ".exitconn" + std::to_string(i), result.centreNode,
                                        result.centreNode, pts, opt.laneWidth, 0.0, LaneKind::Connector,
                                        opt.speedLimit, opt.allowedClasses, LinkPriority::Priority);
        result.exitConnector[i] = lane;
        net.addSuccessor(lane, result.exit[i]);
    }
    // circulating arcs: merge_i -> diverge_{next}, next = i+circSign (mod 4 in CCW indexing);
    // plus a short arm segment diverge_i -> merge_i in front of each arm, so the
    // circulating carriageway is continuous (no teleporting across the arm opening).
    auto arcPoints = [&](double a0, double sweepSigned, int samples) {
        std::vector<Vec2> pts;
        for (int k = 0; k <= samples; ++k) {
            double ang = a0 + sweepSigned * static_cast<double>(k) / samples;
            pts.push_back(ringPoint(ang));
        }
        return pts;
    };
    for (int i = 0; i < 4; ++i) {
        int next = ((i + (circSign > 0 ? 1 : 3)) % 4);
        double a0 = theta[i] + circSign * dm;
        double sweep = (theta[next] - circSign * dd - a0) * circSign;
        while (sweep <= 0) sweep += 2.0 * 3.141592653589793;
        LaneId lane = addLaneWithPoints(net, prefix + ".arc" + std::to_string(i), result.centreNode,
                                        result.centreNode, arcPoints(a0, circSign * sweep, 8), opt.laneWidth, 0.0,
                                        LaneKind::Connector, opt.speedLimit, opt.allowedClasses,
                                        LinkPriority::Priority);
        result.arc[i] = lane;
        double aArm0 = theta[i] - circSign * dd;
        LaneId armLane = addLaneWithPoints(net, prefix + ".armarc" + std::to_string(i), result.centreNode,
                                           result.centreNode, arcPoints(aArm0, circSign * (dm + dd), 4), opt.laneWidth,
                                           0.0, LaneKind::Connector, opt.speedLimit, opt.allowedClasses,
                                           LinkPriority::Priority);
        result.armArc[i] = armLane;
    }
    for (int i = 0; i < 4; ++i) {
        int next = ((i + (circSign > 0 ? 1 : 3)) % 4);
        net.addSuccessor(result.entryConnector[i], result.arc[i]);
        net.addSuccessor(result.arc[i], result.exitConnector[next]);
        net.addSuccessor(result.arc[i], result.armArc[next]);
        net.addSuccessor(result.armArc[i], result.arc[i]);
    }

    // Conflicts: entry merges (Yield vs circulating Priority) + geometric crossings.
    int conflictIdx = 0;
    auto addConflict = [&](LaneId la, double sa, LaneId lb, double sb, ConflictType type,
                           ConflictPriority pa, ConflictPriority pb, const std::string& tag) {
        Conflict c;
        c.id = prefix + ".conflict" + tag + std::to_string(conflictIdx++);
        c.laneA = la; c.sA = sa; c.laneB = lb; c.sB = sb; c.type = type;
        c.priorityA = pa; c.priorityB = pb;
        net.addConflict(c);
    };
    for (int i = 0; i < 4; ++i) {
        const Lane* entry = net.lane(result.entryConnector[i]);
        const Lane* arc = net.lane(result.arc[i]);
        const Lane* armArc = net.lane(result.armArc[i]);
        if (entry && arc) {
            addConflict(result.entryConnector[i], std::max(0.0, entry->length - 1.0), result.arc[i], 0.5,
                        ConflictType::Merge, ConflictPriority::Yield, ConflictPriority::Priority, ".merge");
        }
        if (entry && armArc) {
            // Circulating traffic approaching the merge on the arm segment in front of this arm.
            addConflict(result.entryConnector[i], std::max(0.0, entry->length - 1.0),
                        result.armArc[i], std::max(0.0, armArc->length - 0.5), ConflictType::Merge,
                        ConflictPriority::Yield, ConflictPriority::Priority, ".mergeArm");
        }
    }
    // Geometric intersections between entry connectors and arcs / exit connectors,
    // and between exit connectors and arcs. Entry side always yields.
    struct LaneRef { LaneId id; int kind; }; // kind 0=entry,1=exit,2=arc
    std::vector<LaneRef> checkLanes;
    for (int i = 0; i < 4; ++i) checkLanes.push_back({result.entryConnector[i], 0});
    for (int i = 0; i < 4; ++i) checkLanes.push_back({result.exitConnector[i], 1});
    for (int i = 0; i < 4; ++i) checkLanes.push_back({result.arc[i], 2});
    for (int i = 0; i < 4; ++i) checkLanes.push_back({result.armArc[i], 2});
    auto firstIntersection = [&](const Lane* la, const Lane* lb, double& sA, double& sB) {
        auto& pa = la->centreline.points();
        auto& pb = lb->centreline.points();
        std::vector<double> startsA{0.0}, startsB{0.0};
        for (std::size_t k = 1; k < pa.size(); ++k) startsA.push_back(startsA.back() + (pa[k] - pa[k - 1]).length());
        for (std::size_t k = 1; k < pb.size(); ++k) startsB.push_back(startsB.back() + (pb[k] - pb[k - 1]).length());
        for (std::size_t ia = 0; ia + 1 < pa.size(); ++ia) {
            for (std::size_t ib = 0; ib + 1 < pb.size(); ++ib) {
                double t = 0, u = 0;
                if (!segmentIntersection(pa[ia], pa[ia + 1], pb[ib], pb[ib + 1], t, u)) continue;
                bool sharedStart = (ia == 0 && ib == 0 && t < 0.01 && u < 0.01);
                bool sharedEnd = (ia + 2 == pa.size() && ib + 2 == pb.size() && t > 0.99 && u > 0.99);
                if (sharedStart || sharedEnd) continue;
                sA = startsA[ia] + t * (pa[ia + 1] - pa[ia]).length();
                sB = startsB[ib] + u * (pb[ib + 1] - pb[ib]).length();
                // ignore intersections very close to a lane start (merge/diverge endpoints)
                if (sA < 0.3 || sB < 0.3) continue;
                return true;
            }
        }
        return false;
    };
    for (std::size_t a = 0; a < checkLanes.size(); ++a) {
        for (std::size_t b = a + 1; b < checkLanes.size(); ++b) {
            const Lane* la = net.lane(checkLanes[a].id);
            const Lane* lb = net.lane(checkLanes[b].id);
            if (!la || !lb) continue;
            double sA = 0, sB = 0;
            if (!firstIntersection(la, lb, sA, sB)) continue;
            // skip the entry/arc merge endpoint region already registered
            ConflictPriority pa = ConflictPriority::Priority, pb = ConflictPriority::Priority;
            if (checkLanes[a].kind == 0) pa = ConflictPriority::Yield;
            if (checkLanes[b].kind == 0) pb = ConflictPriority::Yield;
            if (checkLanes[a].kind == 1 && checkLanes[b].kind == 2) pa = ConflictPriority::Yield;
            if (checkLanes[b].kind == 1 && checkLanes[a].kind == 2) pb = ConflictPriority::Yield;
            addConflict(checkLanes[a].id, sA, checkLanes[b].id, sB, ConflictType::Crossing, pa, pb, ".cross");
        }
    }
    return result;
}

LaneId addPedestrianCrossing(Network& net, const std::string& id, LaneId vehicleLane, double vehicleS,
                             Vec2 from, Vec2 to, double width, ConflictPriority vehiclePriority, bool allowBicycles) {
    uint32_t allowed = classMask(GtuClass::Pedestrian);
    if (allowBicycles) allowed |= classMask(GtuClass::Bicycle);
    NodeId n1 = getOrCreateNode(net, id + ".from", from);
    NodeId n2 = getOrCreateNode(net, id + ".to", to);
    LaneId pedLane = addLaneWithPoints(net, id, n1, n2, {from, to}, width, 0.0, LaneKind::Footpath, std::nullopt, allowed);
    const Lane* ped = net.lane(pedLane);
    // Pedestrian longitudinal position of the crossing point: project vehicle-lane
    // crossing point onto the pedestrian lane (arc length from `from`).
    double pedS = 0.0;
    if (ped && ped->length > 0) {
        Vec2 dir = (to - from).normalized();
        Vec2 closest = from + dir * ((net.lane(vehicleLane) ? net.lane(vehicleLane)->pointAt(vehicleS) : from) - from).dot(dir);
        pedS = (closest - from).length();
    }
    Conflict c;
    c.id = id + ".conflict";
    c.laneA = vehicleLane; c.sA = vehicleS;
    c.laneB = pedLane; c.sB = pedS;
    c.type = ConflictType::PedestrianCrossing;
    c.priorityA = vehiclePriority;
    c.priorityB = ConflictPriority::Priority;
    net.addConflict(c);
    return pedLane;
}

} // namespace rdte
