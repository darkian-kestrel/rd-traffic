#pragma once
#include "network.hpp"
#include <optional>
#include <string>
#include <vector>

namespace rdte {

// Native neutral network interchange format ("RDTE-NETWORK 1", decision D2
// option (c) in docs/ROADMAP_DECISIONS.md): a line-oriented, SI-unit text
// format designed for RDTE. Converters from OpenDRIVE/OTS-XML/city data are
// expected to emit this format; the engine itself stays dependency-free.
//
// Grammar (one directive per line, '#' starts a comment, blank lines ignored):
//   RDTE-NETWORK 1                                   (must be the first directive)
//   name <token>
//   handedness <left|right>
//   node <id> <x> <y> [heading]
//   lane <id> <startNode> <endNode> <width> <kind> <speedKmh|-1> <enforced0/1> <classMask> <linkPriority>
//   point <laneId> <x> <y>                           (centreline points, in order, >= 2 per lane)
//   successor <fromLaneId> <toLaneId>
//   leftneighbour <laneId> <otherLaneId>
//   rightneighbour <laneId> <otherLaneId>
//   lanechange <laneId> <left|right> <0|1>           (stripe permeability)
//   limit <laneId> <className> <kmh>                 (per-class speed limit)
//   conflict <id> <laneA> <sA> <laneB> <sB> <type> <priorityA> <priorityB>
//   generateconflicts                                (run the general conflict generator after load)
//
// kind: Road BusLane BicyclePath Footpath Shoulder Connector
// linkPriority: priority none yield stop allstop busstop
// type: crossing merge split pedestriancrossing
// priority: priority yield stop allstop split
// className: Car Bus Truck Motorcycle Bicycle Pedestrian Van Emergency Moped
//
// External ids (nodes, lanes, conflicts) are preserved verbatim. Handedness
// is network configuration, never baked into geometry. Malformed input fails
// explicitly: every problem is reported with its line number and no partial
// network is returned (no silent drops).

struct ImportResult {
    std::optional<Network> network;
    std::vector<std::string> errors;
    [[nodiscard]] bool ok() const { return network.has_value() && errors.empty(); }
};

// General conflict generation for arbitrary lane networks (OTS ConflictBuilder
// analogue): scans every pair of non-neighbour lanes for centreline segment
// intersections and registers Crossing/Merge/Split conflicts with priorities
// from defaultConflictPriorities. Normal successor continuations (shared
// end/start point joined by a successor link) are skipped. Returns the number
// of conflicts added. Existing conflicts are kept.
int generateConflicts(Network& net, const std::string& idPrefix = "gen");

ImportResult parseNetworkText(const std::string& text);
ImportResult loadNetworkFile(const std::string& path);
// Serialises a network to the same format; parseNetworkText(exportNetworkText(n))
// round-trips ids/topology for valid builder-made networks.
std::string exportNetworkText(const Network& net);

} // namespace rdte
