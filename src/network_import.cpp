#include "rdte/network_import.hpp"
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>

namespace rdte {
namespace {

bool parseDouble(const std::string& tok, double& out) {
    if (tok.empty()) return false;
    char* end = nullptr;
    out = std::strtod(tok.c_str(), &end);
    return end != nullptr && *end == '\0' && std::isfinite(out);
}
bool parseInt(const std::string& tok, long long& out) {
    if (tok.empty()) return false;
    char* end = nullptr;
    out = std::strtoll(tok.c_str(), &end, 10);
    return end != nullptr && *end == '\0';
}
std::vector<std::string> tokenize(std::string line) {
    if (auto hash = line.find('#'); hash != std::string::npos) line.erase(hash);
    std::vector<std::string> toks;
    std::istringstream iss(line);
    std::string t;
    while (iss >> t) toks.push_back(t);
    return toks;
}
std::optional<LaneKind> parseKind(const std::string& s) {
    if (s == "Road") return LaneKind::Road;
    if (s == "BusLane") return LaneKind::BusLane;
    if (s == "BicyclePath") return LaneKind::BicyclePath;
    if (s == "Footpath") return LaneKind::Footpath;
    if (s == "Shoulder") return LaneKind::Shoulder;
    if (s == "Connector") return LaneKind::Connector;
    return std::nullopt;
}
const char* kindName(LaneKind k) {
    switch (k) {
        case LaneKind::Road: return "Road";
        case LaneKind::BusLane: return "BusLane";
        case LaneKind::BicyclePath: return "BicyclePath";
        case LaneKind::Footpath: return "Footpath";
        case LaneKind::Shoulder: return "Shoulder";
        case LaneKind::Connector: return "Connector";
    }
    return "Road";
}
std::optional<LinkPriority> parseLinkPriority(const std::string& s) {
    if (s == "priority") return LinkPriority::Priority;
    if (s == "none") return LinkPriority::None;
    if (s == "yield") return LinkPriority::Yield;
    if (s == "stop") return LinkPriority::Stop;
    if (s == "allstop") return LinkPriority::AllStop;
    if (s == "busstop") return LinkPriority::BusStop;
    return std::nullopt;
}
const char* linkPriorityName(LinkPriority p) {
    switch (p) {
        case LinkPriority::Priority: return "priority";
        case LinkPriority::None: return "none";
        case LinkPriority::Yield: return "yield";
        case LinkPriority::Stop: return "stop";
        case LinkPriority::AllStop: return "allstop";
        case LinkPriority::BusStop: return "busstop";
    }
    return "none";
}
std::optional<ConflictType> parseConflictType(const std::string& s) {
    if (s == "crossing") return ConflictType::Crossing;
    if (s == "merge") return ConflictType::Merge;
    if (s == "split") return ConflictType::Split;
    if (s == "pedestriancrossing") return ConflictType::PedestrianCrossing;
    return std::nullopt;
}
const char* conflictTypeName(ConflictType t) {
    switch (t) {
        case ConflictType::Crossing: return "crossing";
        case ConflictType::Merge: return "merge";
        case ConflictType::Split: return "split";
        case ConflictType::PedestrianCrossing: return "pedestriancrossing";
    }
    return "crossing";
}
std::optional<ConflictPriority> parseConflictPriority(const std::string& s) {
    if (s == "priority") return ConflictPriority::Priority;
    if (s == "yield") return ConflictPriority::Yield;
    if (s == "stop") return ConflictPriority::Stop;
    if (s == "allstop") return ConflictPriority::AllStop;
    if (s == "split") return ConflictPriority::Split;
    return std::nullopt;
}
const char* conflictPriorityName(ConflictPriority p) {
    switch (p) {
        case ConflictPriority::Priority: return "priority";
        case ConflictPriority::Yield: return "yield";
        case ConflictPriority::Stop: return "stop";
        case ConflictPriority::AllStop: return "allstop";
        case ConflictPriority::Split: return "split";
    }
    return "yield";
}
std::optional<GtuClass> parseClassName(const std::string& s) {
    if (s == "Car") return GtuClass::Car;
    if (s == "Bus") return GtuClass::Bus;
    if (s == "Truck") return GtuClass::Truck;
    if (s == "Motorcycle") return GtuClass::Motorcycle;
    if (s == "Bicycle") return GtuClass::Bicycle;
    if (s == "Pedestrian") return GtuClass::Pedestrian;
    if (s == "Van") return GtuClass::Van;
    if (s == "Emergency") return GtuClass::Emergency;
    if (s == "Moped") return GtuClass::Moped;
    return std::nullopt;
}

struct LaneDraft {
    std::string id;
    std::string startNode;
    std::string endNode;
    double width = 0;
    LaneKind kind = LaneKind::Road;
    std::optional<Speed> speedLimit;
    bool speedEnforced = false;
    uint32_t classMask = allClassMask();
    LinkPriority linkPriority = LinkPriority::None;
    std::vector<Vec2> points;
    std::map<GtuClass, Speed> limitsByClass;
    bool canChangeLeft = true;
    bool canChangeRight = true;
    double lateralOffset = 0.0;
    int line = 0;
};

} // namespace

ImportResult parseNetworkText(const std::string& text) {
    ImportResult result;
    auto& errors = result.errors;
    std::string name = "imported";
    Handedness handedness = Handedness::Right;
    bool haveHandedness = false;
    bool generate = false;
    bool headerSeen = false;

    std::vector<Node> nodes;
    std::map<std::string, int> nodeIndex;
    std::vector<LaneDraft> drafts;
    std::map<std::string, int> laneIndex;
    struct Rel { std::string from, to; int line; };
    std::vector<Rel> successors, leftNeighbours, rightNeighbours;
    struct ConflictDraft { Conflict c; std::string laneA, laneB; int line; };
    std::vector<ConflictDraft> conflictDrafts;

    std::istringstream input(text);
    std::string rawLine;
    int lineNo = 0;
    auto errAt = [&](int ln, const std::string& msg) {
        errors.push_back("line " + std::to_string(ln) + ": " + msg);
    };
    while (std::getline(input, rawLine)) {
        ++lineNo;
        auto toks = tokenize(rawLine);
        if (toks.empty()) continue;
        const std::string& dir = toks[0];
        if (!headerSeen) {
            if (dir != "RDTE-NETWORK" || toks.size() != 2 || toks[1] != "1") {
                errAt(lineNo, "first directive must be 'RDTE-NETWORK 1'");
                return result;
            }
            headerSeen = true;
            continue;
        }
        if (dir == "name") {
            if (toks.size() != 2) errAt(lineNo, "name expects 1 argument");
            else name = toks[1];
        } else if (dir == "handedness") {
            if (toks.size() != 2 || (toks[1] != "left" && toks[1] != "right")) {
                errAt(lineNo, "handedness expects left|right");
            } else {
                handedness = toks[1] == "left" ? Handedness::Left : Handedness::Right;
                haveHandedness = true;
            }
        } else if (dir == "node") {
            double x = 0, y = 0, h = 0;
            if (toks.size() < 4 || toks.size() > 5 || !parseDouble(toks[2], x) || !parseDouble(toks[3], y) ||
                (toks.size() == 5 && !parseDouble(toks[4], h))) {
                errAt(lineNo, "node expects <id> <x> <y> [heading]");
            } else if (nodeIndex.count(toks[1])) {
                errAt(lineNo, "duplicate node id '" + toks[1] + "'");
            } else {
                nodeIndex[toks[1]] = static_cast<int>(nodes.size());
                nodes.push_back(Node{toks[1], Vec2{x, y}, h});
            }
        } else if (dir == "lane") {
            long long enforced = 0, mask = 0;
            double width = 0, kmh = 0;
            auto kind = toks.size() == 10 ? parseKind(toks[5]) : std::nullopt;
            auto lp = toks.size() == 10 ? parseLinkPriority(toks[9]) : std::nullopt;
            if (toks.size() != 10 || !parseDouble(toks[4], width) || !parseDouble(toks[6], kmh) ||
                !parseInt(toks[7], enforced) || !parseInt(toks[8], mask) || !kind || !lp) {
                errAt(lineNo, "lane expects <id> <startNode> <endNode> <width> <kind> <speedKmh> <enforced> <classMask> <linkPriority>");
            } else if (width <= 0) {
                errAt(lineNo, "lane width must be positive");
            } else if (enforced != 0 && enforced != 1) {
                errAt(lineNo, "lane enforced flag must be 0 or 1");
            } else if (laneIndex.count(toks[1])) {
                errAt(lineNo, "duplicate lane id '" + toks[1] + "'");
            } else {
                LaneDraft d;
                d.id = toks[1];
                d.startNode = toks[2];
                d.endNode = toks[3];
                d.width = width;
                d.kind = *kind;
                if (kmh > 0) d.speedLimit = Speed::kmh(kmh);
                else if (kmh != -1) errAt(lineNo, "lane speedKmh must be > 0 or -1 (no limit)");
                d.speedEnforced = enforced == 1;
                d.classMask = static_cast<uint32_t>(mask);
                d.linkPriority = *lp;
                d.line = lineNo;
                laneIndex[toks[1]] = static_cast<int>(drafts.size());
                drafts.push_back(std::move(d));
            }
        } else if (dir == "point") {
            double x = 0, y = 0;
            auto it = toks.size() == 4 ? laneIndex.find(toks[1]) : laneIndex.end();
            if (it == laneIndex.end() || !parseDouble(toks[2], x) || !parseDouble(toks[3], y)) {
                errAt(lineNo, "point expects <laneId> <x> <y> with a declared lane");
            } else {
                drafts[it->second].points.push_back(Vec2{x, y});
            }
        } else if (dir == "successor" || dir == "leftneighbour" || dir == "rightneighbour") {
            if (toks.size() != 3) {
                errAt(lineNo, dir + " expects <fromLaneId> <toLaneId>");
            } else if (dir == "successor") successors.push_back(Rel{toks[1], toks[2], lineNo});
            else if (dir == "leftneighbour") leftNeighbours.push_back(Rel{toks[1], toks[2], lineNo});
            else rightNeighbours.push_back(Rel{toks[1], toks[2], lineNo});
        } else if (dir == "offset") {
            double v = 0;
            auto it = toks.size() == 3 ? laneIndex.find(toks[1]) : laneIndex.end();
            if (it == laneIndex.end() || !parseDouble(toks[2], v)) {
                errAt(lineNo, "offset expects <laneId> <lateralOffset>");
            } else {
                drafts[it->second].lateralOffset = v;
            }
        } else if (dir == "lanechange") {
            long long v = 0;
            auto it = toks.size() == 4 ? laneIndex.find(toks[1]) : laneIndex.end();
            if (it == laneIndex.end() || (toks[2] != "left" && toks[2] != "right") || !parseInt(toks[3], v) ||
                (v != 0 && v != 1)) {
                errAt(lineNo, "lanechange expects <laneId> <left|right> <0|1>");
            } else if (toks[2] == "left") drafts[it->second].canChangeLeft = v == 1;
            else drafts[it->second].canChangeRight = v == 1;
        } else if (dir == "limit") {
            double kmh = 0;
            auto it = toks.size() == 4 ? laneIndex.find(toks[1]) : laneIndex.end();
            auto cls = toks.size() == 4 ? parseClassName(toks[2]) : std::nullopt;
            if (it == laneIndex.end() || !cls || !parseDouble(toks[3], kmh) || kmh <= 0) {
                errAt(lineNo, "limit expects <laneId> <className> <positive kmh>");
            } else {
                drafts[it->second].limitsByClass[*cls] = Speed::kmh(kmh);
            }
        } else if (dir == "conflict") {
            double sA = 0, sB = 0;
            auto type = toks.size() == 9 ? parseConflictType(toks[6]) : std::nullopt;
            auto pa = toks.size() == 9 ? parseConflictPriority(toks[7]) : std::nullopt;
            auto pb = toks.size() == 9 ? parseConflictPriority(toks[8]) : std::nullopt;
            if (toks.size() != 9 || !parseDouble(toks[3], sA) || !parseDouble(toks[5], sB) || !type || !pa || !pb) {
                errAt(lineNo, "conflict expects <id> <laneA> <sA> <laneB> <sB> <type> <priorityA> <priorityB>");
            } else {
                ConflictDraft cd;
                cd.c.id = toks[1];
                cd.laneA = toks[2];
                cd.c.sA = sA;
                cd.laneB = toks[4];
                cd.c.sB = sB;
                cd.c.type = *type;
                cd.c.priorityA = *pa;
                cd.c.priorityB = *pb;
                cd.line = lineNo;
                conflictDrafts.push_back(cd);
            }
        } else if (dir == "generateconflicts") {
            if (toks.size() != 1) errAt(lineNo, "generateconflicts takes no arguments");
            else generate = true;
        } else {
            errAt(lineNo, "unknown directive '" + dir + "'");
        }
    }
    if (!headerSeen) {
        errors.insert(errors.begin(), "missing 'RDTE-NETWORK 1' header");
        return result;
    }
    (void)haveHandedness; // handedness defaults to right when unspecified

    auto resolveLane = [&](const std::string& id, int ln, const char* what) -> LaneId {
        auto it = laneIndex.find(id);
        if (it == laneIndex.end()) {
            errAt(ln, std::string(what) + " references unknown lane '" + id + "'");
            return kNoLane;
        }
        return static_cast<LaneId>(it->second);
    };
    auto resolveNode = [&](const std::string& id, int ln) -> NodeId {
        if (id == "-") return kNoNode; // explicit "no node" (exported for node-less lanes)
        auto it = nodeIndex.find(id);
        if (it == nodeIndex.end()) {
            errAt(ln, "lane references unknown node '" + id + "'");
            return kNoNode;
        }
        return static_cast<NodeId>(it->second);
    };

    Network net(name, handedness);
    for (auto& n : nodes) net.addNode(n.id, n.position, n.heading);
    for (auto& d : drafts) {
        if (d.points.size() < 2) errAt(d.line, "lane '" + d.id + "' needs at least 2 points");
        Lane lane;
        lane.id = d.id;
        lane.startNode = resolveNode(d.startNode, d.line);
        lane.endNode = resolveNode(d.endNode, d.line);
        lane.centreline.setPoints(d.points);
        lane.width = d.width;
        lane.kind = d.kind;
        lane.speedLimit = d.speedLimit;
        lane.speedLimitEnforced = d.speedEnforced;
        lane.allowedClasses = d.classMask;
        lane.speedLimitsByClass = d.limitsByClass;
        lane.linkPriority = d.linkPriority;
        lane.canChangeLeft = d.canChangeLeft;
        lane.canChangeRight = d.canChangeRight;
        lane.lateralOffset = d.lateralOffset;
        net.addLane(std::move(lane));
    }
    for (auto& r : successors) {
        LaneId f = resolveLane(r.from, r.line, "successor");
        LaneId t = resolveLane(r.to, r.line, "successor");
        if (f >= 0 && t >= 0) net.addSuccessor(f, t);
    }
    for (auto& r : leftNeighbours) {
        LaneId f = resolveLane(r.from, r.line, "leftneighbour");
        LaneId t = resolveLane(r.to, r.line, "leftneighbour");
        if (f >= 0 && t >= 0) net.lane(f)->leftNeighbours.push_back(t);
    }
    for (auto& r : rightNeighbours) {
        LaneId f = resolveLane(r.from, r.line, "rightneighbour");
        LaneId t = resolveLane(r.to, r.line, "rightneighbour");
        if (f >= 0 && t >= 0) net.lane(f)->rightNeighbours.push_back(t);
    }
    for (auto& cd : conflictDrafts) {
        Conflict c = cd.c;
        c.laneA = resolveLane(cd.laneA, cd.line, "conflict");
        c.laneB = resolveLane(cd.laneB, cd.line, "conflict");
        if (c.laneA >= 0 && c.laneB >= 0) net.addConflict(c);
    }
    if (generate) generateConflicts(net);
    for (auto& e : net.validate()) errors.push_back("network validation: " + e);
    if (!errors.empty()) return result;
    result.network = std::move(net);
    return result;
}

ImportResult loadNetworkFile(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        ImportResult r;
        r.errors.push_back("cannot open network file: " + path);
        return r;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return parseNetworkText(ss.str());
}

std::string exportNetworkText(const Network& net) {
    std::ostringstream out;
    out << std::setprecision(17); // full double round-trip fidelity for ids/geometry/topology
    out << "RDTE-NETWORK 1\n";
    std::string safeName = net.name();
    for (char& ch : safeName) if (ch == ' ' || ch == '\t') ch = '_'; // format is token-based
    if (safeName.empty()) safeName = "network";
    out << "name " << safeName << "\n";
    out << "handedness " << (net.handedness() == Handedness::Left ? "left" : "right") << "\n";
    for (auto& n : net.nodes())
        out << "node " << n.id << " " << n.position.x << " " << n.position.y << " " << n.heading << "\n";
    for (auto& l : net.lanes()) {
        const Node* sn = (l.startNode >= 0 && static_cast<std::size_t>(l.startNode) < net.nodes().size())
                             ? &net.nodes()[l.startNode] : nullptr;
        const Node* en = (l.endNode >= 0 && static_cast<std::size_t>(l.endNode) < net.nodes().size())
                             ? &net.nodes()[l.endNode] : nullptr;
        out << "lane " << l.id << " " << (sn ? sn->id : "-") << " " << (en ? en->id : "-") << " " << l.width << " "
            << kindName(l.kind) << " " << (l.speedLimit ? std::to_string(l.speedLimit->kmh()) : std::string("-1"))
            << " " << (l.speedLimitEnforced ? 1 : 0) << " " << l.allowedClasses << " "
            << linkPriorityName(l.linkPriority) << "\n";
        for (auto& p : l.centreline.points()) out << "point " << l.id << " " << p.x << " " << p.y << "\n";
        if (l.lateralOffset != 0.0) out << "offset " << l.id << " " << l.lateralOffset << "\n";
        if (!l.canChangeLeft) out << "lanechange " << l.id << " left 0\n";
        if (!l.canChangeRight) out << "lanechange " << l.id << " right 0\n";
        for (auto& kv : l.speedLimitsByClass)
            out << "limit " << l.id << " " << gtuClassName(kv.first) << " " << kv.second.kmh() << "\n";
    }
    for (std::size_t i = 0; i < net.lanes().size(); ++i) {
        auto& l = net.lanes()[i];
        for (auto s : l.successors)
            if (s >= 0 && static_cast<std::size_t>(s) < net.lanes().size())
                out << "successor " << l.id << " " << net.lanes()[s].id << "\n";
        for (auto nb : l.leftNeighbours)
            if (nb >= 0 && static_cast<std::size_t>(nb) < net.lanes().size())
                out << "leftneighbour " << l.id << " " << net.lanes()[nb].id << "\n";
        for (auto nb : l.rightNeighbours)
            if (nb >= 0 && static_cast<std::size_t>(nb) < net.lanes().size())
                out << "rightneighbour " << l.id << " " << net.lanes()[nb].id << "\n";
    }
    std::size_t conflictIdx = 0;
    for (auto& c : net.conflicts()) {
        auto* la = net.lane(c.laneA);
        auto* lb = net.lane(c.laneB);
        if (!la || !lb) continue;
        out << "conflict " << (c.id.empty() ? ("conflict" + std::to_string(conflictIdx++)) : c.id) << " " << la->id << " " << c.sA << " " << lb->id
            << " " << c.sB << " " << conflictTypeName(c.type) << " " << conflictPriorityName(c.priorityA) << " "
            << conflictPriorityName(c.priorityB) << "\n";
    }
    return out.str();
}

} // namespace rdte
