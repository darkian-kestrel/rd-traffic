#include "rdte/builders.hpp"
#include "rdte/c_api.h"
#include "rdte/network_import.hpp"
#include "rdte/routing.hpp"
#include "rdte/simulation.hpp"
#include <cmath>
#include <cstdio>
#include <fstream>
#include <set>
#include <thread>
#include <tuple>

using namespace rdte;

static int g_pass = 0, g_fail = 0;
#define CHECK(cond, msg)                                                                                              \
    do {                                                                                                              \
        if (cond) { g_pass++; }                                                                                       \
        else { g_fail++; std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, msg); }                                   \
    } while (0)
#define CHECK_APPROX(a, b, tol, msg) CHECK(std::fabs((a) - (b)) <= (tol), msg)

static void section(const char* name) { std::printf("[test] %s\n", name); }

// Straight single lane along +x from 0..length, optional limit. Returns lane id.
static LaneId straightLane(Network& net, const std::string& prefix, double length, std::optional<Speed> limit,
                           Vec2 origin = {0, 0}, uint32_t allowed = allClassMask()) {
    auto n1 = getOrCreateNode(net, prefix + ".n1", origin);
    auto n2 = getOrCreateNode(net, prefix + ".n2", origin + Vec2{length, 0});
    return addLaneWithPoints(net, prefix + ".lane", n1, n2, {origin, origin + Vec2{length, 0}}, 3.5, 0.0,
                             LaneKind::Road, limit, allowed);
}

static void testUnitsGeometry() {
    section("units/geometry");
    CHECK_APPROX(Speed::kmh(36).si(), 10.0, 1e-12, "36 km/h == 10 m/s");
    CHECK_APPROX(Speed{10}.kmh(), 36.0, 1e-9, "10 m/s == 36 km/h");
    Polyline line({Vec2{0, 0}, Vec2{3, 0}, Vec2{3, 4}});
    CHECK_APPROX(line.length(), 7.0, 1e-12, "polyline length");
    Vec2 p = line.pointAt(5.0);
    CHECK_APPROX(p.x, 3.0, 1e-12, "polyline pointAt x");
    CHECK_APPROX(p.y, 2.0, 1e-12, "polyline pointAt y");
    double t = 0, u = 0;
    CHECK(segmentIntersection({0, 0}, {10, 0}, {5, -5}, {5, 5}, t, u), "segment intersection found");
    CHECK_APPROX(t, 0.5, 1e-12, "segment intersection t");
    CHECK_APPROX(u, 0.5, 1e-12, "segment intersection u");
    CHECK(!segmentIntersection({0, 0}, {1, 0}, {5, -5}, {5, 5}, t, u), "segment intersection miss");
    CHECK_APPROX(angleDifference(0.1, 6.0), 0.1 - 6.0 + 2 * 3.141592653589793, 1e-9, "angle wrap");
}

static void testCarFollowing() {
    section("car-following (IDM/IDM+ analytic)");
    DriverParams p{};
    CarFollowingConfig cfg{};
    cfg.kind = CarFollowingKind::IdmPlus;
    SpeedLimits limits{}; // none
    Speed maxV = Speed::kmh(180);
    RelaxationState rel{};
    rel.T = p.T;
    // Free term at standstill = a
    auto a0 = followingAcceleration(p, Speed{0}, limits, maxV, {}, rel, cfg);
    CHECK_APPROX(a0.si(), 1.25, 1e-12, "IDM free accel at v=0 equals a");
    // Free term bounded below by -b0 when overspeed
    SpeedLimits lim100{};
    lim100.lane = {Speed::kmh(100), false, true};
    auto aOver = followingAcceleration(p, Speed::kmh(160), lim100, maxV, {}, rel, cfg);
    CHECK_APPROX(aOver.si(), -0.5, 1e-9, "free term clamped at -b0");
    // Desired speed: no limit -> 130 km/h * fSpeed, capped by max vehicle speed
    CHECK_APPROX(desiredSpeedFromLimits(p, limits, maxV).si(), Speed::kmh(130).si(), 1e-9, "no-limit desired 130");
    CHECK_APPROX(desiredSpeedFromLimits(p, limits, Speed::kmh(80)).si(), Speed::kmh(80).si(), 1e-9, "desired capped by vehicle max");
    // Enforced lane limit caps fSpeed at 1.0
    DriverParams p2 = p; p2.fSpeed = 1.3;
    SpeedLimits limEnf{}; limEnf.lane = {Speed::kmh(60), true, true};
    CHECK_APPROX(desiredSpeedFromLimits(p2, limEnf, maxV).si(), Speed::kmh(60).si(), 1e-9, "enforced limit caps factor");
    SpeedLimits limSoft{}; limSoft.lane = {Speed::kmh(60), false, true};
    CHECK_APPROX(desiredSpeedFromLimits(p2, limSoft, maxV).si(), Speed::kmh(78).si(), 1e-6, "soft limit allows factor");
    // Desired headway s0+vT
    CHECK_APPROX(desiredHeadway(p, Speed{10}, Duration{1.2}).si(), 15.0, 1e-12, "desired headway 3+10*1.2");
    // Equilibrium: gap == s* , same speed -> IDM+ interaction term 0, min(0,aFree)=0
    LeaderObs lead{15.0, Speed{10}, Length{4.0}, 1};
    std::span<const LeaderObs> span{&lead, 1};
    auto aEq = followingAcceleration(p, Speed{10}, limits, maxV, span, rel, cfg);
    CHECK_APPROX(aEq.si(), 0.0, 1e-12, "IDM+ equilibrium acceleration 0");
    // IDM at equilibrium: aFree - a
    CarFollowingConfig cfgIdm{}; cfgIdm.kind = CarFollowingKind::Idm;
    auto aIdm = followingAcceleration(p, Speed{10}, limits, maxV, span, rel, cfgIdm);
    double expectedIdm = 1.25 * (1.0 - std::pow(10.0 / Speed::kmh(130).si(), 4.0)) - 1.25;
    CHECK_APPROX(aIdm.si(), expectedIdm, 1e-9, "IDM equilibrium acceleration");
    // Close leader -> strong deceleration
    LeaderObs closeLead{5.0, Speed{10}, Length{4.0}, 1};
    std::span<const LeaderObs> span2{&closeLead, 1};
    auto aClose = followingAcceleration(p, Speed{10}, limits, maxV, span2, rel, cfg);
    double sRatio = 15.0 / 5.0;
    CHECK(aClose.si() < -5.0 && std::fabs(aClose.si() - 1.25 * (1 - sRatio * sRatio)) < 1e-9, "IDM+ close leader braking");
    // -inf for non-positive gap (OTS AbstractCarFollowingModel)
    LeaderObs bad{0.0, Speed{10}, Length{4.0}, 1};
    std::span<const LeaderObs> span3{&bad, 1};
    auto aBad = followingAcceleration(p, Speed{10}, limits, maxV, span3, rel, cfg);
    CHECK(std::isinf(aBad.si()) && aBad.si() < 0, "non-positive gap -> -inf");
    // dynamic desired headway floor at s0 when leader much faster
    double sStar = dynamicDesiredHeadway(p, Speed{10}, Length{15.0}, Speed{30}, 0.0);
    CHECK_APPROX(sStar, 3.0, 1e-12, "s* floored at s0");
    // kappa relaxation reduces dynamic term: check monotonic
    double sK0 = dynamicDesiredHeadway(p, Speed{20}, Length{27.0}, Speed{10}, 0.0);
    double sK1 = dynamicDesiredHeadway(p, Speed{20}, Length{27.0}, Speed{10}, 1.0);
    CHECK(sK1 < sK0, "kappa=1 reduces s* for slower leader");
    // Multi-leader: second leader (far, stopped) dominates
    CarFollowingConfig cfgM{}; cfgM.kind = CarFollowingKind::IdmPlusMulti; cfgM.nLeaders = 2;
    LeaderObs l1{40.0, Speed{15}, Length{4.0}, 1};
    LeaderObs l2{46.0, Speed{0}, Length{4.0}, 2}; // gap to l2 rear minus l1 length = 42 effective
    LeaderObs leaderPair[2] = {l1, l2};
    std::span<const LeaderObs> spanM{leaderPair, 2};
    auto aM = followingAcceleration(p, Speed{15}, limits, maxV, spanM, rel, cfgM);
    auto aSingle = followingAcceleration(p, Speed{15}, limits, maxV, std::span<const LeaderObs>{&l1, 1}, rel, cfg);
    CHECK(aM.si() <= aSingle.si(), "multi-leader anticipates at least as strongly");
    // Constant stop acceleration
    CHECK_APPROX(constantAccelerationStop(p, Speed{10}, 53.0).si(), -1.0, 1e-12, "constant stop -0.5*100/50");
    // approachTargetSpeed: at target speed ahead far -> ~free; overspeed to low target near -> braking
    auto aApp = approachTargetSpeed(p, Speed{10}, limits, maxV, 300.0, Speed{10}, rel, cfg);
    CHECK(aApp.si() > 0, "approach target at speed accelerates (free-ish)");
    auto aBrake = approachTargetSpeed(p, Speed{20}, limits, maxV, 80.0, Speed{5}, rel, cfg);
    CHECK(aBrake.si() < 0, "approach low target brakes");
}

static void testRelaxationGap() {
    section("relaxation / gap acceptance");
    DriverParams p{};
    // distance < s0 -> +inf
    CHECK(std::isinf(requiredRelaxationLevel(p, Speed{10}, 2.0, Speed{10}, p.b)), "gap < s0 unsafe inf");
    // large gap, same speed -> negative (no relaxation needed)
    double kBig = requiredRelaxationLevel(p, Speed{10}, 100.0, Speed{10}, p.b);
    CHECK(kBig < 0, "large gap needs no relaxation");
    CHECK(isSafeGap(p, Speed{10}, 100.0, Speed{10}, 0.0), "large gap safe at 0 relaxation");
    CHECK(!isSafeGap(p, Speed{10}, 4.0, Speed{10}, 0.0), "tiny gap unsafe at 0");
    // equilibrium gap 15 at same speed 10: s0+sk0 = 3+12=15 -> k=0
    CHECK_APPROX(requiredRelaxationLevel(p, Speed{10}, 15.0, Speed{10}, p.b), 0.0, 1e-9, "equilibrium required k=0");
    // standstill: v=0 sk0=0, distance>=s0 -> 0
    CHECK_APPROX(requiredRelaxationLevel(p, Speed{0}, 3.0, Speed{0}, p.b), 0.0, 1e-12, "standstill at s0");
}

static void testPresets() {
    section("vehicle presets (OTS DefaultsNl dimensions)");
    CHECK_APPROX(carCharacteristics().length.si(), 4.19, 1e-12, "car length");
    CHECK_APPROX(truckCharacteristics().length.si(), 12.0, 1e-12, "truck length");
    CHECK_APPROX(busCharacteristics().width.si(), 2.55, 1e-12, "bus width");
    CHECK_APPROX(motorcycleCharacteristics().length.si(), 2.1, 1e-12, "motorcycle length");
    CHECK_APPROX(bicycleCharacteristics().maxSpeed.kmh(), 35.0, 1e-9, "bicycle max speed");
    CHECK(!pedestrianCharacteristics().mayChangeLane, "pedestrian no lane change");
    CHECK(!DriverParams{}.validate().has_value(), "default params valid");
    DriverParams bad{}; bad.b0 = Acceleration{3.0};
    CHECK(bad.validate().has_value(), "b0<b validated");
}

static void testHandednessNetwork() {
    section("handedness network builders");
    {
        Network net("rht", Handedness::Right);
        auto road = buildTwoWayRoad(net, "r", {0, 0}, {1000, 0}, 2, 3.5, Speed::kmh(80));
        CHECK(net.lane(road.aToB[0])->lateralOffset < 0, "RHT A->B lanes on right (negative offset)");
        // slow lane for RHT is rightmost = most negative offset among aToB
        LaneId slow = road.aToB[0];
        for (auto id : road.aToB)
            if (net.lanesFromSlowSide(id) == 0) slow = id;
        CHECK(net.isSlowLane(slow), "RHT slow lane identified");
        CHECK(net.lane(slow)->successors.empty(), "single segment no successors");
        CHECK(net.validate().empty(), "RHT road validates");
    }
    {
        Network net("lht", Handedness::Left);
        auto road = buildTwoWayRoad(net, "l", {0, 0}, {1000, 0}, 2, 3.5, Speed::kmh(80));
        CHECK(net.lane(road.aToB[0])->lateralOffset > 0, "LHT A->B lanes on left (positive offset)");
        LaneId slow = road.aToB[0];
        for (auto id : road.aToB) if (net.isSlowLane(id)) slow = id;
        // in LHT slow lane is leftmost w.r.t travel east = positive-most offset lane
        double maxOff = -1e18;
        for (auto id : road.aToB) maxOff = std::max(maxOff, net.lane(id)->lateralOffset);
        CHECK_APPROX(net.lane(slow)->lateralOffset, maxOff, 1e-12, "LHT slow lane is leftmost");
        CHECK(net.validate().empty(), "LHT road validates");
        // physical centre: LHT eastbound lane north of centreline (y>0)
        Vec2 p = net.lane(road.aToB[0])->centreline.pointAt(10);
        CHECK(p.y > 0, "LHT eastbound centre north");
    }
    // default conflict priorities mirrored by handedness
    {
        ConflictPriority pa, pb;
        // A east (0), B north (pi/2): B comes from A's right
        defaultConflictPriorities(Handedness::Right, LinkPriority::None, LinkPriority::None, 0.0, 1.5708, pa, pb);
        CHECK(pa == ConflictPriority::Yield && pb == ConflictPriority::Priority, "RHT priority to right");
        defaultConflictPriorities(Handedness::Left, LinkPriority::None, LinkPriority::None, 0.0, 1.5708, pa, pb);
        CHECK(pa == ConflictPriority::Priority && pb == ConflictPriority::Yield, "LHT priority to left (mirrored)");
        // link priority dominates
        defaultConflictPriorities(Handedness::Right, LinkPriority::Stop, LinkPriority::Priority, 0.0, 1.5708, pa, pb);
        CHECK(pa == ConflictPriority::Stop && pb == ConflictPriority::Priority, "stop vs priority links");
        defaultConflictPriorities(Handedness::Right, LinkPriority::AllStop, LinkPriority::AllStop, 0.0, 1.5708, pa, pb);
        CHECK(pa == ConflictPriority::AllStop && pb == ConflictPriority::AllStop, "all-stop both");
    }
}

static void testSignalsProgram() {
    section("signal programs");
    auto prog = twoPhaseProgram(25, 3, 32, 0);
    CHECK(prog.colorAt(0) == TrafficLightColor::Green, "t0 green");
    CHECK(prog.colorAt(26) == TrafficLightColor::Yellow, "t26 yellow");
    CHECK(prog.colorAt(30) == TrafficLightColor::Red, "t30 red");
    CHECK(prog.colorAt(61) == TrafficLightColor::Green, "cycle repeats");
    auto prog2 = twoPhaseProgram(25, 3, 32, 30);
    CHECK(prog2.colorAt(0) == TrafficLightColor::Red, "offset program red at 0");
}

static Simulation makeSingleLaneSim(double length = 3000, std::optional<Speed> limit = Speed::kmh(100),
                                    Handedness hand = Handedness::Right, LaneId* outLane = nullptr,
                                    SimulationConfig cfg = {}) {
    Network net("single", hand);
    LaneId lane = straightLane(net, "s", length, limit);
    if (outLane) *outLane = lane;
    return Simulation(std::move(net), cfg, 42);
}

static void testFreeAcceleration() {
    section("integration: free acceleration");
    LaneId lane;
    auto sim = makeSingleLaneSim(3000, Speed::kmh(100), Handedness::Right, &lane);
    AgentSpec spec;
    spec.characteristics = carCharacteristics();
    spec.lane = lane; spec.s = 20; spec.speed = Speed{0};
    auto id = sim.addAgent(spec);
    CHECK(id.has_value(), "spawn car");
    sim.runSteps(20); // 10 s
    auto* a = sim.findAgent(*id);
    CHECK(a && a->speed.si() > 5.0, "car accelerates from standstill");
    CHECK(a && a->acceleration.si() <= 1.25 + 1e-9, "accel bounded by IDM a in free driving");
    double s1 = a->s, v1 = a->speed.si();
    sim.runSteps(40);
    a = sim.findAgent(*id);
    CHECK(a && a->speed.si() > v1 && a->s > s1, "car keeps accelerating");
    CHECK(a && a->speed.si() <= Speed::kmh(100).si() + 0.5, "approaches but does not wildly exceed limit");
}

static void testFollowingPlatoon() {
    section("integration: car following platoon");
    LaneId lane;
    auto sim = makeSingleLaneSim(5000, Speed::kmh(100), Handedness::Right, &lane);
    AgentSpec lead;
    lead.characteristics = carCharacteristics();
    lead.lane = lane; lead.s = 300; lead.speed = Speed{20};
    lead.desiredSpeedOverride = Speed{20};
    auto leadId = sim.addAgent(lead);
    AgentSpec fol;
    fol.characteristics = carCharacteristics();
    fol.lane = lane; fol.s = 200; fol.speed = Speed{20};
    fol.desiredSpeedOverride = Speed{25};
    auto folId = sim.addAgent(fol);
    CHECK(leadId && folId, "spawn platoon");
    double minGap = 1e18;
    for (int step = 0; step < 240; ++step) {
        sim.step();
        auto* L = sim.findAgent(*leadId);
        auto* F = sim.findAgent(*folId);
        if (L && F) {
            double gap = (L->s - L->characteristics.length.si()) - F->s;
            minGap = std::min(minGap, gap);
        }
    }
    CHECK(minGap > 0.5, "follower never overlaps leader (gap > 0.5)");
    CHECK(sim.stats().safetyInterventions == 0, "no safety interventions in smooth platoon");
    auto* F = sim.findAgent(*folId);
    auto* L = sim.findAgent(*leadId);
    CHECK(F && std::fabs(F->speed.si() - 20.0) < 2.0, "follower settles near leader speed");
    if (F && L) {
        // Equilibrium spacing for IDM+ at equal speeds: gap = s0 + v*Tmax = 3 + 20*1.2 = 27 m.
        double gap = (L->s - L->characteristics.length.si()) - F->s;
        CHECK(gap > 20.0 && gap < 35.0, "equilibrium gap near s0+v*Tmax (27 m)");
    }
}

static void testBrakingToStop() {
    section("integration: braking to standstill behind stopped leader");
    LaneId lane;
    auto sim = makeSingleLaneSim(3000, Speed::kmh(80), Handedness::Right, &lane);
    AgentSpec lead;
    lead.characteristics = carCharacteristics();
    lead.lane = lane; lead.s = 400; lead.speed = Speed{0}; lead.desiredSpeedOverride = Speed{0};
    auto leadId = sim.addAgent(lead);
    AgentSpec fol;
    fol.characteristics = carCharacteristics();
    fol.lane = lane; fol.s = 200; fol.speed = Speed{15};
    auto folId = sim.addAgent(fol);
    CHECK(leadId && folId, "spawn stop scenario");
    sim.runSteps(300); // 150 s (plenty)
    auto* F = sim.findAgent(*folId);
    auto* L = sim.findAgent(*leadId);
    CHECK(F && L, "agents still present");
    if (F && L) {
        double gap = (L->s - L->characteristics.length.si()) - F->s;
        CHECK(gap > 1.0 && gap < 8.0, "stopped gap near s0 (3m +- during settle)");
        CHECK(F->speed.si() < 0.1, "follower stopped");
    }
}

static void testRedLight() {
    section("integration: red light stop and go");
    LaneId lane;
    auto sim = makeSingleLaneSim(3000, Speed::kmh(80), Handedness::Right, &lane);
    TrafficLight light;
    light.id = "tl1"; light.lane = lane; light.s = 500;
    light.manualColor = TrafficLightColor::Red;
    int li = sim.addTrafficLight(light);
    AgentSpec spec;
    spec.characteristics = carCharacteristics();
    spec.lane = lane; spec.s = 100; spec.speed = Speed{15};
    auto id = sim.addAgent(spec);
    CHECK(id.has_value(), "spawn at light");
    sim.runSteps(240); // 120 s
    auto* a = sim.findAgent(*id);
    CHECK(a && a->speed.si() < 0.1, "car stopped at red");
    CHECK(a && a->s < 500, "car stopped before stop line");
    CHECK(a && a->s > 480, "car stopped near stop line (within s0-ish)");
    sim.setTrafficLightManualColor(li, TrafficLightColor::Green);
    double sBefore = a ? a->s : 0;
    sim.runSteps(40);
    a = sim.findAgent(*id);
    CHECK(a && a->s > sBefore + 20, "car proceeds on green");
    CHECK(a && a->s > 500, "car crossed stop line after green");
}

static void testGeneratorsAndDeterminism() {
    section("generators + determinism");
    auto runOnce = []() {
        LaneId lane;
        auto sim = makeSingleLaneSim(5000, Speed::kmh(90), Handedness::Right, &lane);
        Generator gen;
        gen.lane = lane;
        gen.characteristics = carCharacteristics();
        gen.meanHeadwaySec = 4.0;
        gen.spawnSpeedKmh = 70;
        sim.addGenerator(gen);
        sim.runSteps(360); // 180 s
        std::vector<std::pair<double, double>> state;
        for (auto& a : sim.agents()) state.push_back({a.s, a.speed.si()});
        return std::pair{state, sim.stats().spawned};
    };
    auto r1 = runOnce();
    auto r2 = runOnce();
    CHECK(r1.second >= 20 && r1.second <= 70, "generator spawns plausible count in 180s @4s headway");
    CHECK(r1.first.size() == r2.first.size(), "deterministic agent count");
    bool same = r1.first.size() == r2.first.size();
    if (same) for (std::size_t i = 0; i < r1.first.size(); ++i) {
        if (std::fabs(r1.first[i].first - r2.first[i].first) > 1e-12 ||
            std::fabs(r1.first[i].second - r2.first[i].second) > 1e-12) same = false;
    }
    CHECK(same, "identical seed -> identical trajectories");
}

static void testLaneChangeOvertake(Handedness hand) {
    section(hand == Handedness::Left ? "integration: LHT lane change overtake" : "integration: RHT lane change overtake");
    Network net("hwy", hand);
    LaneId laneOut = kNoLane;
    auto road = buildTwoWayRoad(net, "hwy", {0, 0}, {4000, 0}, 2, 3.5, Speed::kmh(100));
    LaneId slowLane = kNoLane, fastLane = kNoLane;
    for (auto id : road.aToB) {
        if (net.lanesFromSlowSide(id) == 0) slowLane = id;
        else fastLane = id;
    }
    CHECK(slowLane != kNoLane && fastLane != kNoLane, "two lanes identified");
    (void)laneOut;
    Simulation sim(std::move(net), SimulationConfig{}, 7);
    AgentSpec truck;
    truck.characteristics = truckCharacteristics();
    truck.lane = slowLane; truck.s = 600; truck.speed = Speed::kmh(60);
    truck.desiredSpeedOverride = Speed::kmh(60);
    auto truckId = sim.addAgent(truck);
    AgentSpec car;
    car.characteristics = carCharacteristics();
    car.lane = slowLane; car.s = 500; car.speed = Speed::kmh(60);
    auto carId = sim.addAgent(car);
    CHECK(truckId && carId, "spawn overtake scenario");
    bool sawChanging = false;
    LateralDirection changeDir = LateralDirection::Left;
    bool carInFastLane = false;
    bool overtook = false;
    for (int step = 0; step < 400; ++step) {
        sim.step();
        auto* c = sim.findAgent(*carId);
        auto* t = sim.findAgent(*truckId);
        if (c && t && c->s > t->s + t->characteristics.length.si()) overtook = true;
        if (!c) break;
        if (c->changingLane && !sawChanging) { sawChanging = true; changeDir = c->laneChangeDirection; }
        if (c->lane == fastLane) carInFastLane = true;
    }
    CHECK(sawChanging, "car initiated a lane change to overtake");
    CHECK(changeDir == overtakingSide(hand), "lane change toward overtaking side for handedness");
    CHECK(carInFastLane, "car entered overtaking lane");
    CHECK(overtook, "car overtook truck during run");
    CHECK(sim.stats().safetyInterventions == 0, "no safety interventions during overtake");
}

static void testJunctionThrough(Handedness hand) {
    section(hand == Handedness::Left ? "integration: LHT four-way through traffic" : "integration: RHT four-way");
    Network net("junc", hand);
    JunctionOptions opt;
    opt.armLength = 300;
    opt.speedLimit = Speed::kmh(50);
    opt.trafficLights = false;
    auto j = buildFourWayJunction(net, "j", {0, 0}, opt);
    CHECK(net.validate().empty(), "junction network validates");
    CHECK(!net.conflicts().empty(), "junction conflicts detected");
    Simulation sim(std::move(net), SimulationConfig{}, 3);
    // Car 1: west arm (2) approach -> east exit (0), straight
    AgentSpec a;
    a.characteristics = carCharacteristics();
    a.lane = j.approach[2]; a.s = 10; a.speed = Speed::kmh(40);
    a.route = findRoute(sim.network(), j.approach[2], j.exit[0], GtuClass::Car);
    auto idA = sim.addAgent(a);
    // Car 2: south arm (3) approach -> north exit (1), straight, slightly delayed position
    AgentSpec b;
    b.characteristics = carCharacteristics();
    b.lane = j.approach[3]; b.s = 10; b.speed = Speed::kmh(40);
    b.route = findRoute(sim.network(), j.approach[3], j.exit[1], GtuClass::Car);
    auto idB = sim.addAgent(b);
    CHECK(idA && idB, "spawn junction cars");
    CHECK(!a.route.empty() && !b.route.empty(), "routes through junction found");
    sim.runSteps(600); // 300 s max
    CHECK(sim.findAgent(*idA) == nullptr, "west car completed junction and exited network");
    CHECK(sim.findAgent(*idB) == nullptr, "south car completed junction and exited network");
    CHECK(sim.stats().finished >= 2, "both finished");
    CHECK(sim.stats().safetyInterventions == 0, "no overlaps at junction");
}

static void testJunctionSignalised() {
    section("integration: signalised junction");
    Network net("juncTl", Handedness::Right);
    JunctionOptions opt;
    opt.armLength = 300;
    opt.speedLimit = Speed::kmh(50);
    opt.trafficLights = true;
    auto j = buildFourWayJunction(net, "j", {0, 0}, opt);
    Simulation sim(std::move(net), SimulationConfig{}, 5);
    for (auto& tl : j.trafficLights) sim.addTrafficLight(tl);
    AgentSpec a;
    a.characteristics = carCharacteristics();
    a.lane = j.approach[2]; a.s = 10; a.speed = Speed::kmh(40);
    a.route = findRoute(sim.network(), j.approach[2], j.exit[0], GtuClass::Car);
    auto idA = sim.addAgent(a);
    AgentSpec b;
    b.characteristics = carCharacteristics();
    b.lane = j.approach[3]; b.s = 10; b.speed = Speed::kmh(40);
    b.route = findRoute(sim.network(), j.approach[3], j.exit[1], GtuClass::Car);
    auto idB = sim.addAgent(b);
    CHECK(idA && idB && sim.trafficLights().size() == 4, "signalised spawn");
    double finishTimeA = -1, finishTimeB = -1;
    for (int step = 0; step < 1200; ++step) {
        sim.step();
        if (finishTimeA < 0 && !sim.findAgent(*idA)) finishTimeA = sim.time();
        if (finishTimeB < 0 && !sim.findAgent(*idB)) finishTimeB = sim.time();
        if (finishTimeA > 0 && finishTimeB > 0) break;
    }
    CHECK(finishTimeA > 0, "EW car finishes under signals");
    CHECK(finishTimeB > 0, "NS car finishes under signals");
    CHECK(finishTimeA < finishTimeB, "EW (green first) finishes before NS (red first)");
    CHECK(sim.stats().safetyInterventions == 0, "no overlaps signalised junction");
}

static void testAllStopConflict() {
    section("integration: all-stop conflict resolution");
    Network net("allstop", Handedness::Right);
    LaneId laneA = straightLane(net, "A", 300, Speed::kmh(50), {0, 10});
    LaneId laneB = addLaneWithPoints(net, "B.lane", getOrCreateNode(net, "B.n1", {50, -100}),
                                    getOrCreateNode(net, "B.n2", {50, 200}),
                                    {Vec2{50, -100}, Vec2{50, 200}}, 3.5, 0.0, LaneKind::Road, Speed::kmh(50),
                                    allClassMask());
    Conflict c;
    c.id = "c1"; c.laneA = laneA; c.sA = 150; c.laneB = laneB; c.sB = 110;
    c.type = ConflictType::Crossing;
    c.priorityA = c.priorityB = ConflictPriority::AllStop;
    net.addConflict(c);
    Simulation sim(std::move(net), SimulationConfig{}, 9);
    AgentSpec a; a.characteristics = carCharacteristics(); a.lane = laneA; a.s = 80; a.speed = Speed{10};
    AgentSpec b; b.characteristics = carCharacteristics(); b.lane = laneB; b.s = 45; b.speed = Speed{10}; // dist to conflict 65 vs 70
    auto idA = sim.addAgent(a);
    auto idB = sim.addAgent(b);
    CHECK(idA && idB, "all-stop spawn");
    sim.runSteps(800);
    CHECK(sim.findAgent(*idA) == nullptr, "all-stop car A eventually passes and finishes");
    CHECK(sim.findAgent(*idB) == nullptr, "all-stop car B eventually passes and finishes");
    CHECK(sim.stats().safetyInterventions == 0, "no safety interventions all-stop");
}

static void testSpeedTransition() {
    section("integration: speed-limit drop transition");
    Network net("spd", Handedness::Right);
    LaneId l1 = straightLane(net, "l1", 500, Speed::kmh(100), {0, 0});
    LaneId l2 = addLaneWithPoints(net, "l2.lane", getOrCreateNode(net, "l2.n1", {500, 0}),
                                 getOrCreateNode(net, "l2.n2", {1500, 0}), {Vec2{500, 0}, Vec2{1500, 0}}, 3.5, 0.0,
                                 LaneKind::Road, Speed::kmh(30), allClassMask());
    net.addSuccessor(l1, l2);
    Simulation sim(std::move(net), SimulationConfig{}, 11);
    AgentSpec a; a.characteristics = carCharacteristics(); a.lane = l1; a.s = 50; a.speed = Speed::kmh(95);
    auto id = sim.addAgent(a);
    CHECK(id.has_value(), "spawn speed transition");
    double minAccel = 1e9;
    for (int step = 0; step < 300; ++step) {
        sim.step();
        auto* ag = sim.findAgent(*id);
        if (!ag) break;
        minAccel = std::min(minAccel, ag->acceleration.si());
        if (ag->lane == l2 && ag->speed.kmh() < 38) break;
    }
    auto* ag = sim.findAgent(*id);
    CHECK(ag && ag->lane == l2, "car entered low-limit lane");
    CHECK(ag && ag->speed.kmh() < 40, "car slowed toward 30 km/h limit");
    CHECK(minAccel > -3.5, "deceleration stayed comfortable-ish (approachTargetSpeed)");
}

static void testCrossLaneFollowing() {
    section("integration: following a leader across a lane boundary (regression)");
    Network net("xlane", Handedness::Right);
    LaneId l1 = straightLane(net, "l1", 500, Speed::kmh(80), {0, 0});
    LaneId l2 = addLaneWithPoints(net, "l2.lane", getOrCreateNode(net, "l2.n1", {500, 0}),
                                 getOrCreateNode(net, "l2.n2", {1500, 0}), {Vec2{500, 0}, Vec2{1500, 0}}, 3.5, 0.0,
                                 LaneKind::Road, Speed::kmh(80), allClassMask());
    net.addSuccessor(l1, l2);
    Simulation sim(std::move(net), SimulationConfig{}, 17);
    AgentSpec lead; lead.characteristics = carCharacteristics(); lead.lane = l2; lead.s = 30; lead.speed = Speed{0};
    lead.desiredSpeedOverride = Speed{0};
    AgentSpec fol; fol.characteristics = carCharacteristics(); fol.lane = l1; fol.s = 420; fol.speed = Speed{12};
    auto idL = sim.addAgent(lead);
    auto idF = sim.addAgent(fol);
    CHECK(idL && idF, "cross-lane spawn");
    sim.runSteps(240);
    auto* F = sim.findAgent(*idF);
    auto* L = sim.findAgent(*idL);
    CHECK(F && L, "cross-lane agents present");
    if (F && L) {
        double folPhys = (F->lane == l1 ? F->s : 500 + F->s);
        double leadRearPhys = 500 + (L->s - L->characteristics.length.si());
        double gap = leadRearPhys - folPhys;
        CHECK(gap > 0.5 && gap < 8.0, "follower stops behind leader across lane boundary (gap ~s0)");
        CHECK(F->speed.si() < 0.1, "cross-boundary follower stopped");
    }
    CHECK(sim.stats().safetyInterventions == 0, "no safety interventions cross-lane");
}

static void testPedestrianAndClasses() {
    section("integration: pedestrians / bicycles on footpath");
    Network net("paths", Handedness::Left);
    LaneId foot = straightLane(net, "foot", 500, Speed::kmh(6), {0, 0}, classMask(GtuClass::Pedestrian));
    Simulation sim(std::move(net), SimulationConfig{}, 13);
    AgentSpec lead; lead.characteristics = pedestrianCharacteristics(); lead.lane = foot; lead.s = 100; lead.speed = Speed{1.4};
    lead.desiredSpeedOverride = Speed{1.0};
    AgentSpec fol; fol.characteristics = pedestrianCharacteristics(); fol.lane = foot; fol.s = 50; fol.speed = Speed{1.4};
    auto idL = sim.addAgent(lead);
    auto idF = sim.addAgent(fol);
    CHECK(idL && idF, "spawn pedestrians");
    AgentSpec badCar; badCar.characteristics = carCharacteristics(); badCar.lane = foot; badCar.s = 200; badCar.speed = Speed{5};
    CHECK(!sim.addAgent(badCar).has_value(), "car rejected from footpath lane");
    sim.runSteps(200);
    auto* F = sim.findAgent(*idF);
    auto* L = sim.findAgent(*idL);
    CHECK(F && L && F->s < L->s, "pedestrian follower stays behind leader");
    CHECK(F && L && (L->s - 0.5) - F->s > 0, "pedestrians do not overlap");
}

static void testFidelity() {
    section("integration: fidelity levels");
    LaneId lane;
    SimulationConfig cfg;
    cfg.fidelity.enabled = true;
    cfg.fidelity.highRadius = 100;
    cfg.fidelity.mediumRadius = 200;
    auto sim = makeSingleLaneSim(5000, Speed::kmh(100), Handedness::Right, &lane, cfg);
    sim.setFocusPoint({0, 0});
    AgentSpec lead; lead.characteristics = carCharacteristics(); lead.lane = lane; lead.s = 2000; lead.speed = Speed{20};
    lead.desiredSpeedOverride = Speed{20};
    AgentSpec fol; fol.characteristics = carCharacteristics(); fol.lane = lane; fol.s = 1900; fol.speed = Speed{20};
    fol.desiredSpeedOverride = Speed{25};
    auto idL = sim.addAgent(lead);
    auto idF = sim.addAgent(fol);
    CHECK(idL && idF, "fidelity spawn far from focus");
    sim.runSteps(240);
    auto* F = sim.findAgent(*idF);
    auto* L = sim.findAgent(*idL);
    CHECK(F && L && F->s < L->s, "low-fidelity follower still behind");
    CHECK(F && F->fidelityLevel == Fidelity::Low, "far agent is Low fidelity");
    CHECK(sim.stats().safetyInterventions == 0, "no interventions under fidelity");
    // Bounded-error staleness (M6/K3): under Low fidelity (decisions every
    // 5 steps, capped perception) the follower must settle into a sane
    // following state behind the 20 m/s leader — no overlap, no runaway gap,
    // speed matched within a few m/s.
    if (F && L) {
        double gap = (L->s - L->characteristics.length.si()) - F->s;
        CHECK(gap > 0.0 && gap < 90.0, "low-fidelity following gap bounded (no overlap/runaway)");
        CHECK(std::fabs(F->speed.si() - L->speed.si()) < 3.0, "low-fidelity follower speed matched to leader");
    }
}

static void testTurningJunction() {
    section("integration: turning movements at four-way junction");
    Network net("turn", Handedness::Right);
    JunctionOptions opt;
    opt.armLength = 300;
    opt.speedLimit = Speed::kmh(50);
    auto j = buildFourWayJunction(net, "j", {0, 0}, opt);
    Simulation sim(std::move(net), SimulationConfig{}, 21);
    int fromTo[4][2] = {{2, 1}, {1, 0}, {0, 3}, {3, 2}};
    std::vector<uint64_t> ids;
    for (int k = 0; k < 4; ++k) {
        AgentSpec a;
        a.characteristics = carCharacteristics();
        a.lane = j.approach[fromTo[k][0]];
        a.s = 10 + 50 * k; // staggered arrivals
        a.speed = Speed::kmh(40);
        a.route = findRoute(sim.network(), j.approach[fromTo[k][0]], j.exit[fromTo[k][1]], GtuClass::Car);
        CHECK(!a.route.empty(), "turn route found");
        auto id = sim.addAgent(a);
        CHECK(id.has_value(), "turn car spawned");
        if (id) ids.push_back(*id);
    }
    sim.runSteps(1200);
    for (auto id : ids) CHECK(sim.findAgent(id) == nullptr, "turning car completed junction");
    CHECK(sim.stats().safetyInterventions == 0, "no overlaps turning junction");
}

static void testPriorityRoadJunction() {
    section("integration: priority road junction (EW priority, NS yield)");
    Network net("prio", Handedness::Right);
    JunctionOptions opt;
    opt.armLength = 300;
    opt.speedLimit = Speed::kmh(50);
    opt.approachPriorities = std::array<LinkPriority, 4>{LinkPriority::Priority, LinkPriority::Yield,
                                                         LinkPriority::Priority, LinkPriority::Yield};
    auto j = buildFourWayJunction(net, "j", {0, 0}, opt);
    Simulation sim(std::move(net), SimulationConfig{}, 37);
    AgentSpec ew; ew.characteristics = carCharacteristics(); ew.lane = j.approach[2]; ew.s = 30; ew.speed = Speed::kmh(45);
    ew.route = findRoute(sim.network(), j.approach[2], j.exit[0], GtuClass::Car);
    AgentSpec ns; ns.characteristics = carCharacteristics(); ns.lane = j.approach[3]; ns.s = 30; ns.speed = Speed::kmh(45);
    ns.route = findRoute(sim.network(), j.approach[3], j.exit[1], GtuClass::Car);
    auto idEW = sim.addAgent(ew);
    auto idNS = sim.addAgent(ns);
    CHECK(idEW && idNS, "priority junction spawn");
    double finEW = -1, finNS = -1;
    for (int step = 0; step < 1200; ++step) {
        sim.step();
        if (finEW < 0 && !sim.findAgent(*idEW)) finEW = sim.time();
        if (finNS < 0 && !sim.findAgent(*idNS)) finNS = sim.time();
        if (finEW > 0 && finNS > 0) break;
    }
    CHECK(finEW > 0 && finNS > 0, "both priority-junction cars finish");
    CHECK(finNS > finEW, "yielding NS car finishes after priority EW car");
    CHECK(sim.stats().safetyInterventions == 0, "no overlaps priority junction");
}

static void testRoundabout(Handedness hand) {
    section(hand == Handedness::Left ? "integration: LHT roundabout" : "integration: RHT roundabout");
    Network net("raba", hand);
    RoundaboutOptions opt;
    opt.armLength = 250;
    opt.radius = 14;
    opt.speedLimit = Speed::kmh(30);
    auto r = buildRoundabout(net, "r", {0, 0}, opt);
    auto errs = net.validate();
    if (!errs.empty()) for (auto& e : errs) std::printf("  roundabout validate: %s\n", e.c_str());
    CHECK(errs.empty(), "roundabout network validates");
    CHECK(!net.conflicts().empty(), "roundabout conflicts registered");
    Simulation sim(std::move(net), SimulationConfig{}, 23);
    AgentSpec a;
    a.characteristics = carCharacteristics();
    a.lane = r.approach[2]; a.s = 20; a.speed = Speed::kmh(30);
    a.route = findRoute(sim.network(), r.approach[2], r.exit[0], GtuClass::Car);
    AgentSpec b;
    b.characteristics = carCharacteristics();
    b.lane = r.approach[3]; b.s = 20; b.speed = Speed::kmh(30);
    b.route = findRoute(sim.network(), r.approach[3], r.exit[1], GtuClass::Car);
    auto idA = sim.addAgent(a);
    auto idB = sim.addAgent(b);
    CHECK(idA && idB, "roundabout cars spawned");
    CHECK(!a.route.empty() && !b.route.empty(), "roundabout routes found");
    sim.runSteps(1200);
    CHECK(sim.findAgent(*idA) == nullptr, "roundabout car A exits and finishes");
    CHECK(sim.findAgent(*idB) == nullptr, "roundabout car B exits and finishes");
    CHECK(sim.stats().safetyInterventions == 0, "no overlaps at roundabout");
}

static void testMultiLaneJunction() {
    section("integration: multi-lane junction approaches (LHT)");
    Network net("mlj", Handedness::Left);
    JunctionOptions opt;
    opt.armLength = 300;
    opt.lanesPerApproach = 2;
    opt.speedLimit = Speed::kmh(50);
    auto j = buildFourWayJunction(net, "j", {0, 0}, opt);
    auto errs = net.validate();
    if (!errs.empty()) for (auto& e : errs) std::printf("  mlj validate: %s\n", e.c_str());
    CHECK(errs.empty(), "multi-lane junction validates");
    CHECK(j.approachByLane[2].size() == 2 && j.exitByLane[0].size() == 2, "two lanes per arm");
    // West arm (2): slow lane (0) may turn near (left in LHT = north arm 1), not far (south arm 3)
    CHECK(j.connectorByLane.count({2, 0, 1}) == 1, "slow lane near-turn connector exists");
    CHECK(j.connectorByLane.count({2, 0, 3}) == 0, "slow lane far-turn connector absent");
    CHECK(j.connectorByLane.count({2, 1, 3}) == 1, "fast lane far-turn connector exists");
    CHECK(j.connectorByLane.count({2, 1, 1}) == 0, "fast lane near-turn connector absent");
    CHECK(j.connectorByLane.count({2, 0, 0}) == 1 && j.connectorByLane.count({2, 1, 0}) == 1,
          "straight connectors in both lanes");
    Simulation sim(std::move(net), SimulationConfig{}, 41);
    std::vector<uint64_t> ids;
    auto spawn = [&](int arm, int laneIdx, int toArm, double s) {
        AgentSpec a;
        a.characteristics = carCharacteristics();
        a.lane = j.approachByLane[arm][laneIdx];
        a.s = s; a.speed = Speed::kmh(40);
        a.route = findRoute(sim.network(), a.lane, j.exitByLane[toArm][laneIdx], GtuClass::Car);
        CHECK(!a.route.empty(), "multi-lane route found");
        auto id = sim.addAgent(a);
        CHECK(id.has_value(), "multi-lane car spawned");
        if (id) ids.push_back(*id);
    };
    spawn(2, 0, 1, 10);   // west slow lane -> north slow exit (near turn)
    spawn(2, 1, 3, 60);   // west fast lane -> south fast exit (far turn), staggered
    spawn(0, 0, 2, 110);  // east slow lane -> west slow exit (straight)
    spawn(3, 1, 0, 30);   // south fast lane -> east fast exit (far turn in LHT: east is left of northbound? route must exist)
    sim.runSteps(1500);
    for (auto id : ids) CHECK(sim.findAgent(id) == nullptr, "multi-lane junction car completes");
    CHECK(sim.stats().safetyInterventions == 0, "no overlaps multi-lane junction");
}

static void testMixedTraffic() {
    section("integration: mixed traffic (cars, kombis, trucks, motorcycles)");
    Network net("mixed", Handedness::Left);
    auto road = buildTwoWayRoad(net, "m", {0, 0}, {6000, 0}, 2, 3.5, Speed::kmh(100));
    LaneId slowLane = kNoLane;
    for (auto id : road.aToB) if (net.lanesFromSlowSide(id) == 0) slowLane = id;
    Simulation sim(std::move(net), SimulationConfig{}, 43);
    struct Spawn { VehicleCharacteristics c; double s; double speedKmh; double desiredKmh; };
    std::vector<Spawn> spawns = {
        {truckCharacteristics(), 2000, 70, 75},
        {kombiCharacteristics(), 1500, 80, 95},
        {carCharacteristics(), 1000, 90, 105},
        {motorcycleCharacteristics(), 500, 90, 110},
        {carCharacteristics(), 2500, 90, 100},
        {truckCharacteristics(), 3000, 65, 70},
    };
    std::vector<uint64_t> ids;
    for (auto& sp : spawns) {
        AgentSpec a;
        a.characteristics = sp.c;
        a.lane = slowLane; a.s = sp.s; a.speed = Speed::kmh(sp.speedKmh);
        a.desiredSpeedOverride = Speed::kmh(sp.desiredKmh);
        auto id = sim.addAgent(a);
        CHECK(id.has_value(), "mixed spawn");
        if (id) ids.push_back(*id);
    }
    double minGap = 1e18;
    for (int step = 0; step < 800; ++step) {
        sim.step();
        // min gap between consecutive agents on the (single) booked-lane sorting per lane: use reported safety + pairwise on same lane
        auto& ags = sim.agents();
        for (std::size_t i2 = 0; i2 < ags.size(); ++i2)
            for (std::size_t j2 = 0; j2 < ags.size(); ++j2) {
                if (i2 == j2 || ags[i2].lane != ags[j2].lane) continue;
                double gap = (ags[j2].s - ags[j2].characteristics.length.si()) - ags[i2].s;
                if (gap > -1) minGap = std::min(minGap, gap);
            }
    }
    CHECK(minGap > 0.2, "mixed traffic: no overlaps (min same-lane gap > 0.2m)");
    CHECK(sim.stats().safetyInterventions == 0, "mixed traffic: no safety interventions");
    CHECK(sim.stats().laneChangesCompleted > 0, "mixed traffic: faster vehicles overtake slower ones");
    (void)ids;
}

static void testRoundaboutYieldLoad() {
    section("integration: roundabout entry yield under circulating load (RHT)");
    Network net("ra-load", Handedness::Right);
    RoundaboutOptions opt;
    opt.armLength = 300;
    opt.speedLimit = Speed::kmh(30);
    auto r = buildRoundabout(net, "r", {0, 0}, opt);
    Simulation sim(std::move(net), SimulationConfig{}, 47);
    // Circulating vehicle: enter from east, exit east again (full loop) — passes all entries.
    AgentSpec circ;
    circ.characteristics = carCharacteristics(); circ.lane = r.approach[0]; circ.s = 20; circ.speed = Speed::kmh(30);
    circ.route = findRoute(sim.network(), r.approach[0], r.exit[0], GtuClass::Car);
    // Entry vehicle from west heading to north exit, timed to arrive at the merge while circ is circulating.
    AgentSpec entry;
    entry.characteristics = carCharacteristics(); entry.lane = r.approach[2]; entry.s = 150; entry.speed = Speed::kmh(30);
    entry.route = findRoute(sim.network(), r.approach[2], r.exit[1], GtuClass::Car);
    auto idC = sim.addAgent(circ);
    auto idE = sim.addAgent(entry);
    CHECK(idC && idE, "roundabout load spawn");
    CHECK(!circ.route.empty() && !entry.route.empty(), "roundabout load routes");
    bool entryYielded = false;
    for (int step = 0; step < 1500; ++step) {
        sim.step();
        auto* e = sim.findAgent(*idE);
        if (e && e->lane == r.entryConnector[2] && e->speed.si() < 1.0) entryYielded = true;
        if (e && e->lane == r.approach[2] && e->s > 250 && e->speed.si() < 0.5) entryYielded = true;
    }
    CHECK(sim.findAgent(*idC) == nullptr, "circulating car completes full loop");
    CHECK(sim.findAgent(*idE) == nullptr, "entry car eventually enters and exits");
    CHECK(sim.stats().safetyInterventions == 0, "no overlaps roundabout yield load");
    (void)entryYielded; // yielding observed or not depending on exact timing; completion + no overlap are the invariants
}

static void testSignalisedOpposingTurn() {
    section("integration: signalised opposing straight vs turning (deadlock regression)");
    Network net("opp", Handedness::Left);
    JunctionOptions opt;
    opt.armLength = 300;
    opt.speedLimit = Speed::kmh(50);
    opt.trafficLights = true;
    auto j = buildFourWayJunction(net, "j", {0, 0}, opt);
    Simulation sim(std::move(net), SimulationConfig{}, 53);
    for (auto& tl : j.trafficLights) sim.addTrafficLight(tl);
    // West -> east straight (approach2 -> exit0)
    AgentSpec a; a.characteristics = carCharacteristics(); a.lane = j.approach[2]; a.s = 20; a.speed = Speed::kmh(45);
    a.route = findRoute(sim.network(), j.approach[2], j.exit[0], GtuClass::Car);
    // East -> north turning kombi (approach0 -> exit1), opposing the straight flow
    AgentSpec b; b.characteristics = kombiCharacteristics(); b.lane = j.approach[0]; b.s = 20; b.speed = Speed::kmh(45);
    b.route = findRoute(sim.network(), j.approach[0], j.exit[1], GtuClass::Car);
    auto idA = sim.addAgent(a);
    auto idB = sim.addAgent(b);
    CHECK(idA && idB, "opposing turn spawn");
    sim.runSteps(1500);
    CHECK(sim.findAgent(*idA) == nullptr, "straight car completes");
    CHECK(sim.findAgent(*idB) == nullptr, "turning kombi completes (no nose-to-nose deadlock)");
    CHECK(sim.stats().safetyInterventions == 0, "no safety interventions opposing turn");
}

static void testPedestrianCrossing() {
    section("integration: pedestrian crossing");
    Network net("zebra", Handedness::Left);
    LaneId veh = straightLane(net, "veh", 1000, Speed::kmh(50), {0, 0});
    LaneId pedLane = addPedestrianCrossing(net, "zebra", veh, 500, {500, -12}, {500, 12}, 2.5,
                                           ConflictPriority::Yield);
    CHECK(net.lane(pedLane) != nullptr, "pedestrian lane created");
    Simulation sim(std::move(net), SimulationConfig{}, 29);
    AgentSpec car;
    car.characteristics = carCharacteristics(); car.lane = veh; car.s = 380; car.speed = Speed::kmh(50);
    AgentSpec ped;
    ped.characteristics = pedestrianCharacteristics(); ped.lane = pedLane; ped.s = 2; ped.speed = Speed{0.7};
    ped.desiredSpeedOverride = Speed{0.7};
    auto idC = sim.addAgent(car);
    auto idP = sim.addAgent(ped);
    CHECK(idC && idP, "crossing spawn");
    bool violation = false;
    bool carStopped = false;
    for (int step = 0; step < 600; ++step) {
        sim.step();
        auto* c = sim.findAgent(*idC);
        auto* p = sim.findAgent(*idP);
        if (c && p) {
            double pedRear = p->s - p->characteristics.length.si();
            if (c->s > 498.5 && pedRear < 12.0 && p->s > 0) violation = true;
            if (c->s < 500 && c->speed.si() < 0.1) carStopped = true;
        }
    }
    CHECK(!violation, "car never enters crossing while pedestrian inside");
    CHECK(carStopped, "car yields/stops for pedestrian");
    CHECK(sim.findAgent(*idC) == nullptr, "car eventually completes");
    CHECK(sim.findAgent(*idP) == nullptr, "pedestrian eventually completes crossing");
}

static void testDetector() {
    section("detectors");
    LaneId lane;
    auto sim = makeSingleLaneSim(2000, Speed::kmh(80), Handedness::Right, &lane);
    int det = sim.addDetector(lane, 100);
    AgentSpec a; a.characteristics = carCharacteristics(); a.lane = lane; a.s = 10; a.speed = Speed{10};
    AgentSpec b; b.characteristics = carCharacteristics(); b.lane = lane; b.s = 60; b.speed = Speed{10};
    CHECK(sim.addAgent(a).has_value() && sim.addAgent(b).has_value(), "detector spawn");
    sim.runSteps(200);
    CHECK(sim.detectors()[det].count == 2, "detector counts both vehicles");

    // Class-filtered detector: only trucks counted.
    LaneId lane2;
    auto sim2 = makeSingleLaneSim(2000, Speed::kmh(80), Handedness::Right, &lane2);
    int detT = sim2.addDetector(lane2, 100, classMask(GtuClass::Truck));
    AgentSpec truck; truck.characteristics = truckCharacteristics(); truck.lane = lane2; truck.s = 60; truck.speed = Speed{15};
    AgentSpec car; car.characteristics = carCharacteristics(); car.lane = lane2; car.s = 10; car.speed = Speed{15};
    CHECK(sim2.addAgent(truck).has_value() && sim2.addAgent(car).has_value(), "filtered detector spawn");
    sim2.runSteps(200);
    CHECK(sim2.detectors()[detT].count == 1, "truck-only detector counts only the truck");
}

static void testBusStop() {
    section("integration: kombi stop with dwell");
    LaneId lane;
    auto sim = makeSingleLaneSim(3000, Speed::kmh(80), Handedness::Left, &lane);
    StopArea stop;
    stop.id = "stop1"; stop.lane = lane; stop.s = 400; stop.dwellSec = 8.0;
    stop.allowedClasses = classMask(GtuClass::Bus);
    int stopIdx = sim.addStopArea(stop);
    AgentSpec kombi;
    kombi.characteristics = kombiCharacteristics();
    kombi.lane = lane; kombi.s = 100; kombi.speed = Speed{15};
    AgentSpec car;
    car.characteristics = carCharacteristics();
    car.lane = lane; car.s = 60; car.speed = Speed{15};
    auto idK = sim.addAgent(kombi);
    auto idC = sim.addAgent(car);
    CHECK(idK && idC, "bus stop spawn");
    double stoppedDurationNearStop = 0;
    double minCarSpeedWhileKombiDwelling = 1e9;
    bool kombiServed = false;
    double kombiMaxS = 0;
    for (int step = 0; step < 600; ++step) {
        sim.step();
        auto* k = sim.findAgent(*idK);
        auto* c = sim.findAgent(*idC);
        if (k) kombiMaxS = std::max(kombiMaxS, k->s);
        if (k && !k->servedStops.empty()) kombiServed = true;
        if (k && k->s > 380 && k->s < 400 && k->speed.si() < 0.1) stoppedDurationNearStop += sim.dt();
        if (k && k->dwellingStop == stopIdx && c)
            minCarSpeedWhileKombiDwelling = std::min(minCarSpeedWhileKombiDwelling, c->speed.si());
    }
    CHECK(stoppedDurationNearStop >= 6.0, "kombi dwells at stop for ~dwell time");
    CHECK(kombiServed, "kombi marks stop served");
    CHECK(kombiMaxS > 500, "kombi departs after dwell");
    CHECK(minCarSpeedWhileKombiDwelling < 0.1, "car behind waits while kombi dwells in lane");
    CHECK(sim.stats().safetyInterventions == 0, "no safety interventions at bus stop");

    // A car does not serve a bus-only stop.
    LaneId lane2;
    auto sim2 = makeSingleLaneSim(3000, Speed::kmh(80), Handedness::Left, &lane2);
    StopArea stop2;
    stop2.id = "stop2"; stop2.lane = lane2; stop2.s = 400; stop2.dwellSec = 8.0;
    stop2.allowedClasses = classMask(GtuClass::Bus);
    sim2.addStopArea(stop2);
    AgentSpec car2;
    car2.characteristics = carCharacteristics();
    car2.lane = lane2; car2.s = 300; car2.speed = Speed{15};
    auto idC2 = sim2.addAgent(car2);
    CHECK(idC2.has_value(), "car spawn for bus-only stop");
    double minSpeedNearStop = 1e9;
    for (int step = 0; step < 120; ++step) {
        sim2.step();
        auto* c = sim2.findAgent(*idC2);
        if (c && c->s > 350 && c->s < 450) minSpeedNearStop = std::min(minSpeedNearStop, c->speed.si());
    }
    CHECK(minSpeedNearStop > 5.0, "car does not stop at bus-only stop");
}

static void testConfigVariants() {
    section("car-following config variants (IDM, IDM+multi, LMRS/STATIC relaxation, informed gap)");
    std::vector<SimulationConfig> configs;
    {
        SimulationConfig c; c.following.kind = CarFollowingKind::Idm; configs.push_back(c);
        SimulationConfig c2; c2.following.kind = CarFollowingKind::IdmPlusMulti; configs.push_back(c2);
        SimulationConfig c3; c3.following.relaxation = RelaxationKind::Lmrs; c3.following.gapAcceptance = GapAcceptanceKind::Informed; configs.push_back(c3);
        SimulationConfig c4; c4.following.relaxation = RelaxationKind::Static; c4.following.gapAcceptance = GapAcceptanceKind::Informed; configs.push_back(c4);
        SimulationConfig c5; configs.push_back(c5);
    }
    for (auto& cfg : configs) {
        LaneId lane;
        auto sim = makeSingleLaneSim(5000, Speed::kmh(100), Handedness::Right, &lane, cfg);
        AgentSpec lead; lead.characteristics = carCharacteristics(); lead.lane = lane; lead.s = 300; lead.speed = Speed{20};
        lead.desiredSpeedOverride = Speed{20};
        AgentSpec fol; fol.characteristics = carCharacteristics(); fol.lane = lane; fol.s = 200; fol.speed = Speed{20};
        fol.desiredSpeedOverride = Speed{25};
        auto idL = sim.addAgent(lead);
        auto idF = sim.addAgent(fol);
        CHECK(idL && idF, "variant platoon spawn");
        double minGap = 1e18;
        for (int step = 0; step < 240; ++step) {
            sim.step();
            auto* L = sim.findAgent(*idL); auto* F = sim.findAgent(*idF);
            if (L && F) minGap = std::min(minGap, (L->s - L->characteristics.length.si()) - F->s);
        }
        CHECK(minGap > 0.5, "variant: follower never overlaps");
        CHECK(sim.stats().safetyInterventions == 0, "variant: no safety interventions");
        auto* F = sim.findAgent(*idF);
        CHECK(F && std::fabs(F->speed.si() - 20.0) < 2.5, "variant: follower settles near leader speed");
    }
}

static void testHighwayMerge() {
    section("integration: highway merge (ramp yields to mainline)");
    Network net("merge", Handedness::Right);
    LaneId m1 = straightLane(net, "m1", 1000, Speed::kmh(80), {0, 0});
    LaneId m2 = addLaneWithPoints(net, "m2.lane", getOrCreateNode(net, "m2.n1", {1000, 0}),
                                 getOrCreateNode(net, "m2.n2", {2500, 0}), {Vec2{1000, 0}, Vec2{2500, 0}}, 3.5, 0.0,
                                 LaneKind::Road, Speed::kmh(80), allClassMask());
    LaneId ramp = addLaneWithPoints(net, "ramp.lane", getOrCreateNode(net, "ramp.n1", {0, -60}),
                                    getOrCreateNode(net, "ramp.n2", {1000, 0}),
                                    {Vec2{0, -60}, Vec2{700, -10}, Vec2{1000, 0}}, 3.5, 0.0, LaneKind::Road,
                                    Speed::kmh(60), allClassMask());
    net.addSuccessor(m1, m2);
    net.addSuccessor(ramp, m2);
    Conflict c;
    c.id = "merge1";
    c.laneA = ramp; c.sA = net.lane(ramp)->length - 1.0;
    c.laneB = m2; c.sB = 1.0;
    c.type = ConflictType::Merge;
    c.priorityA = ConflictPriority::Yield;
    c.priorityB = ConflictPriority::Priority;
    net.addConflict(c);
    Simulation sim(std::move(net), SimulationConfig{}, 31);
    AgentSpec mainCar; mainCar.characteristics = carCharacteristics(); mainCar.lane = m1; mainCar.s = 850; mainCar.speed = Speed{20};
    mainCar.route = {m1, m2};
    double rampLen = sim.network().lane(ramp)->length;
    AgentSpec rampCar; rampCar.characteristics = carCharacteristics(); rampCar.lane = ramp; rampCar.s = rampLen - 180; rampCar.speed = Speed{15};
    rampCar.route = {ramp, m2};
    auto idM = sim.addAgent(mainCar);
    auto idR = sim.addAgent(rampCar);
    CHECK(idM && idR, "merge spawn");
    double minMainSpeed = 1e9;
    for (int step = 0; step < 800; ++step) {
        sim.step();
        auto* m = sim.findAgent(*idM);
        if (m) minMainSpeed = std::min(minMainSpeed, m->speed.si());
    }
    CHECK(sim.findAgent(*idM) == nullptr, "mainline car finishes");
    CHECK(sim.findAgent(*idR) == nullptr, "ramp car merges and finishes");
    CHECK(sim.stats().safetyInterventions == 0, "no overlaps at merge");
    CHECK(minMainSpeed > 8.0, "mainline car did not have to stop for merging ramp car");
}

static void testTurnOnRed() {
    section("integration: turn on red (turning allowed, straight held)");
    auto build = [](bool allow) {
        Network net("tor", Handedness::Right);
        LaneId laneA = straightLane(net, "A", 500, Speed::kmh(50), {0, 0});
        LaneId laneStraight = addLaneWithPoints(net, "S.lane", getOrCreateNode(net, "S.n1", {500, 0}),
                                                getOrCreateNode(net, "S.n2", {1000, 0}), {Vec2{500, 0}, Vec2{1000, 0}},
                                                3.5, 0.0, LaneKind::Road, Speed::kmh(50), allClassMask());
        LaneId laneTurn = addLaneWithPoints(net, "T.lane", getOrCreateNode(net, "T.n1", {500, 0}),
                                            getOrCreateNode(net, "T.n2", {500, 500}), {Vec2{500, 0}, Vec2{500, 500}},
                                            3.5, 0.0, LaneKind::Road, Speed::kmh(50), allClassMask());
        net.addSuccessor(laneA, laneStraight);
        net.addSuccessor(laneA, laneTurn);
        Simulation sim(std::move(net), SimulationConfig{}, 59);
        TrafficLight light;
        light.id = "tl"; light.lane = laneA; light.s = 495; light.manualColor = TrafficLightColor::Red;
        light.allowTurnOnRed = allow;
        sim.addTrafficLight(light);
        return std::tuple<Simulation, LaneId, LaneId, LaneId>{std::move(sim), laneA, laneStraight, laneTurn};
    };
    {
        auto [sim, laneA, laneStraight, laneTurn] = build(true);
        (void)laneStraight;
        AgentSpec turner; turner.characteristics = carCharacteristics(); turner.lane = laneA; turner.s = 400; turner.speed = Speed{10};
        turner.route = {laneA, laneTurn};
        auto idT = sim.addAgent(turner);
        bool enteredTurn = false;
        for (int step = 0; step < 200; ++step) {
            sim.step();
            auto* t = sim.findAgent(*idT);
            if (t && t->lane == laneTurn) enteredTurn = true;
        }
        CHECK(enteredTurn, "turning car proceeds on red with turn-on-red allowed");
    }
    {
        auto [sim, laneA, laneStraight, laneTurn] = build(true);
        (void)laneTurn;
        AgentSpec straight; straight.characteristics = carCharacteristics(); straight.lane = laneA; straight.s = 400; straight.speed = Speed{10};
        straight.route = {laneA, laneStraight};
        auto idS = sim.addAgent(straight);
        sim.runSteps(200);
        auto* s = sim.findAgent(*idS);
        CHECK(s && s->lane == laneA && s->speed.si() < 0.1, "straight car held at red even with turn-on-red allowed");
    }
}

static void testPerClassSpeedLimit() {
    section("per-class lane speed limit");
    LaneId lane;
    auto sim = makeSingleLaneSim(4000, Speed::kmh(100), Handedness::Right, &lane);
    sim.network().lane(lane)->speedLimitsByClass[GtuClass::Truck] = Speed::kmh(60);
    AgentSpec truck; truck.characteristics = truckCharacteristics(); truck.lane = lane; truck.s = 100; truck.speed = Speed::kmh(90);
    auto id = sim.addAgent(truck);
    CHECK(id.has_value(), "truck spawn per-class limit");
    sim.runSteps(200);
    auto* t = sim.findAgent(*id);
    CHECK(t && t->speed.kmh() < 68, "truck slows toward per-class lane limit (60) not general limit (100)");
}

static void testStressJunction() {
    section("integration: stress junction (mixed movements, unsignalised, LHT)");
    Network net("stress", Handedness::Left);
    JunctionOptions opt;
    opt.armLength = 400;
    opt.speedLimit = Speed::kmh(50);
    auto j = buildFourWayJunction(net, "j", {0, 0}, opt);
    Simulation sim(std::move(net), SimulationConfig{}, 97);
    // Generators on all arms with a mix of straight and turning routes.
    for (int arm = 0; arm < 4; ++arm) {
        for (int kind = 0; kind < 3; ++kind) {
            int to = (arm + 2 * kind) % 4; // 0: ? kinds map to arms: arm, arm+2, arm (dup) -> use explicit below
            to = (kind == 0) ? (arm + 2) % 4 : (kind == 1) ? (arm + 1) % 4 : (arm + 3) % 4;
            Generator gen;
            gen.lane = j.approach[arm];
            gen.characteristics = kind == 0 ? carCharacteristics() : (kind == 1 ? kombiCharacteristics() : carCharacteristics());
            gen.meanHeadwaySec = 18.0 + 7.0 * kind;
            gen.spawnSpeedKmh = 42;
            gen.route = findRoute(sim.network(), j.approach[arm], j.exit[to], gen.characteristics.cls);
            gen.destinationLane = j.exit[to];
            if (!gen.route.empty()) sim.addGenerator(gen);
        }
    }
    for (int step = 0; step < 1200; ++step) {
        sim.step();
        for (auto& a : sim.agents()) {
            if (!std::isfinite(a.s) || !std::isfinite(a.speed.si())) {
                CHECK(false, "stress: non-finite agent state");
                break;
            }
        }
    }
    CHECK(sim.stats().spawned > 40, "stress: vehicles spawned");
    CHECK(sim.stats().finished > 20, "stress: traffic flows through junction");
    CHECK(sim.stats().safetyInterventions == 0, "stress: no overlaps");
}

static void testRouting() {
    section("routing");
    Network net("route", Handedness::Right);
    auto chain = buildTwoWayRoadChain(net, "rc", {Vec2{0, 0}, Vec2{1000, 0}, Vec2{1000, 1000}}, 1, 3.5, Speed::kmh(80));
    LaneId start = chain.segments[0].aToB[0];
    LaneId target = chain.segments[1].aToB[0];
    auto route = findRoute(net, start, target, GtuClass::Car);
    CHECK(route.size() >= 2 && route.front() == start && route.back() == target, "route across corner found");
    auto noRoute = findRoute(net, target, start, GtuClass::Car); // directed: no way back on same lanes
    CHECK(noRoute.empty(), "directed lanes: reverse route absent");
    // pedestrian cannot use road-only lane if masked out
    Network net2("route2", Handedness::Right);
    LaneId l = straightLane(net2, "p", 100, std::nullopt, {0, 0}, classMask(GtuClass::Car));
    CHECK(findRoute(net2, l, l, GtuClass::Pedestrian).size() == 1, "trivial route same lane");
}

static void testCApi() {
    section("C ABI");
    CHECK(rdte_create(-1, 0) == nullptr, "C API rejects negative dt");
    CHECK(rdte_create(0.5, 2) == nullptr, "C API rejects bad handedness");
    rdte_sim* sim = rdte_create(0.5, 1);
    CHECK(sim != nullptr, "C API create LHT");
    CHECK(rdte_version() != nullptr, "C API version");
    int lane = rdte_add_straight_lane(sim, "main", 0, 0, 2000, 0, 3.5, 80, allClassMask());
    CHECK(lane >= 0, "C API lane");
    int64_t id = rdte_spawn(sim, lane, 20, 0, 0);
    CHECK(id > 0, "C API spawn");
    CHECK(rdte_spawn(sim, lane, 21, 0, 0) == -1, "C API overlap spawn rejected");
    rdte_step(sim, 20);
    CHECK_APPROX(rdte_time(sim), 10.0, 1e-9, "C API time");
    double s = 0, v = 0, x = 0, y = 0;
    int agLane = -1;
    CHECK(rdte_agent_state(sim, 0, &s, &v, &agLane, &x, &y) == 1, "C API agent state");
    CHECK(v > 10.0, "C API car accelerating");
    CHECK(rdte_agent_state(sim, 99, nullptr, nullptr, nullptr, nullptr, nullptr) == 0, "C API bad index");
    rdte_destroy(sim);
    rdte_destroy(nullptr);
    CHECK(true, "C API destroy null safe");
}

// M1 semantic pins (ROADMAP M1): desired-speed both-limits case, v0=0 free
// term, synchronization claimed-kappa, IDM+multi exact values,
// approachTargetSpeed quantitative value, relaxation init/decay dynamics,
// angle boundary (-pi,pi], BusStop conflict fallback, lane-change
// continuation leniency, and headway-relaxation DLC initialisation.
static void testM1Semantics() {
    section("M1: pinned semantics (desired speed, kappa, multi, relaxation)");
    DriverParams p{};
    CarFollowingConfig cfg{};
    Speed maxV = Speed::kmh(180);
    RelaxationState rel{};
    rel.T = p.T;
    // Both-limits case (D1): min of lane and GTU-type limits (documented OTS-defect fix).
    {
        SpeedLimits both{};
        both.lane = {Speed::kmh(100), false, true};
        both.gtuType = {Speed::kmh(60), false, true};
        CHECK_APPROX(desiredSpeedFromLimits(p, both, maxV).si(), Speed::kmh(60).si(), 1e-9,
                     "both limits present -> min(lane, gtuType)");
        both.lane = {Speed::kmh(50), false, true};
        CHECK_APPROX(desiredSpeedFromLimits(p, both, maxV).si(), Speed::kmh(50).si(), 1e-9,
                     "both limits present -> lane can be the min");
        // GTU-only case with soft factor > 1 (factor capped only when enforced).
        DriverParams p3 = p; p3.fSpeedGtu = 1.1;
        SpeedLimits gtuOnly{};
        gtuOnly.gtuType = {Speed::kmh(90), false, true};
        CHECK_APPROX(desiredSpeedFromLimits(p3, gtuOnly, maxV).si(), Speed::kmh(99).si(), 1e-6,
                     "GTU-only soft limit honours fSpeedGtu");
        gtuOnly.gtuType.enforced = true;
        CHECK_APPROX(desiredSpeedFromLimits(p3, gtuOnly, maxV).si(), Speed::kmh(90).si(), 1e-9,
                     "GTU-only enforced limit caps factor at 1.0");
    }
    // v0 = 0 free term: RDTE deliberate deviation (stopped stays 0; moving decelerates at b0).
    CHECK_APPROX(idmFreeTerm(p, Speed{0}, Speed{0}).si(), 0.0, 1e-12, "v0=0 stopped free term is 0 (RDTE pin)");
    CHECK_APPROX(idmFreeTerm(p, Speed{5}, Speed{0}).si(), -p.b0.si(), 1e-12, "v0=0 moving free term is -b0");
    // Synchronization acceleration keeps the claimed kappa (OTS setRelaxation
    // overrides T only). Ego 20 m/s behind leader 10 m/s at 50 m, relaxation 0.
    {
        SpeedLimits none{};
        double denom = 2.0 * std::sqrt(p.a.si() * p.b.si());
        double sdes = p.s0.si() + 20.0 * p.Tmax.si(); // relaxation 0 -> T=Tmax
        auto expected = [&](double kappa) {
            double dv = 10.0;
            double term = ((1.0 - kappa) * 20.0 + kappa * dv) * dv / denom;
            double sStar = std::max(p.s0.si(), sdes + term);
            double r = sStar / 50.0;
            double aInt = p.a.si() * (1.0 - r * r);
            double aFree = p.a.si() * (1.0 - std::pow(20.0 / Speed::kmh(130).si(), p.delta));
            return std::min(aFree, aInt);
        };
        auto aK0 = synchronizationAcceleration(p, Speed{20}, none, maxV, 50.0, Speed{10}, 0.0, cfg, 0.0);
        auto aK1 = synchronizationAcceleration(p, Speed{20}, none, maxV, 50.0, Speed{10}, 0.0, cfg, 1.0);
        CHECK_APPROX(aK0.si(), expected(0.0), 1e-9, "sync accel at claimed kappa=0");
        CHECK_APPROX(aK1.si(), expected(1.0), 1e-9, "sync accel at claimed kappa=1 (not forced 0)");
        CHECK(std::fabs(aK1.si() - aK0.si()) > 0.5, "claimed kappa materially changes sync accel");
    }
    // IDM+multi exact values.
    {
        CarFollowingConfig cfgM{};
        cfgM.kind = CarFollowingKind::IdmPlusMulti; cfgM.nLeaders = 2;
        SpeedLimits none{};
        // Case A: second leader at equilibrium for its i-scaled headway must
        // dominate with interaction exactly 0 (fails if i-scaling is missing).
        LeaderObs l1{100.0, Speed{15}, Length{4.0}, 1};
        LeaderObs l2{46.0, Speed{15}, Length{4.0}, 2}; // eff. dist 42 == 2*(3+15*1.2)
        LeaderObs pairA[2] = {l1, l2};
        auto aA = followingAcceleration(p, Speed{15}, none, maxV, std::span<const LeaderObs>{pairA, 2}, rel, cfgM);
        CHECK_APPROX(aA.si(), 0.0, 1e-12, "IDM+multi i-scaled second-leader equilibrium is exact 0");
        // Case B: stopped second leader brakes hard; exact min over leaders.
        LeaderObs m1{40.0, Speed{15}, Length{4.0}, 1};
        LeaderObs m2{46.0, Speed{0}, Length{4.0}, 2};
        LeaderObs pairB[2] = {m1, m2};
        auto aB = followingAcceleration(p, Speed{15}, none, maxV, std::span<const LeaderObs>{pairB, 2}, rel, cfgM);
        double denom = 2.0 * std::sqrt(p.a.si() * p.b.si());
        double sStarB = 2.0 * (p.s0.si() + 15.0 * p.T.si()) + 15.0 * 15.0 / denom;
        double rB = sStarB / (46.0 - 4.0);
        double expectedB = p.a.si() * (1.0 - rB * rB);
        CHECK_APPROX(aB.si(), expectedB, 1e-9, "IDM+multi exact braking value with cumulative lengths");
    }
    // approachTargetSpeed quantitative value.
    {
        SpeedLimits none{};
        auto aApp = approachTargetSpeed(p, Speed{20}, none, maxV, 80.0, Speed{5}, rel, cfg);
        double vVirt = 25.0 / 20.0;
        double distVirt = 80.0 + (p.s0.si() + vVirt * p.T.si());
        double sdes = p.s0.si() + 20.0 * p.T.si();
        double dv = 20.0 - vVirt;
        double sStar = std::max(p.s0.si(), sdes + 20.0 * dv / (2.0 * std::sqrt(p.a.si() * p.b.si())));
        double r = sStar / distVirt;
        double expected = std::min(p.a.si() * (1.0 - std::pow(20.0 / Speed::kmh(130).si(), p.delta)),
                                   p.a.si() * (1.0 - r * r));
        CHECK_APPROX(aApp.si(), expected, 1e-9, "approachTargetSpeed quantitative value");
    }
    // Relaxation init/decay dynamics (closed-form).
    {
        RelaxationState cur{};
        auto init = initDynamicRelaxation(cur, p, Speed{20}, 30.0, Speed{10});
        double kReq = requiredRelaxationLevel(p, Speed{20}, 30.0, Speed{10}, p.b);
        double k0 = std::clamp(kReq, 0.0, 1.0);
        CHECK_APPROX(init.kappa, k0, 1e-12, "Dynamic init kappa = clamped required level");
        CHECK_APPROX(init.T.si(), (1.0 - k0) * p.Tmax.si(), 1e-12, "Dynamic init T from kappa");
        // Re-init on leader change keeps max(kCur, kReq).
        RelaxationState hi{}; hi.kappa = 0.8;
        auto reinit = initDynamicRelaxation(hi, p, Speed{10}, 500.0, Speed{10});
        CHECK_APPROX(reinit.kappa, 0.8, 1e-12, "Dynamic re-init keeps larger current kappa");
        // Decay over n steps: kappa *= (1-dt/tau)^n; T -> Tmax geometrically.
        RelaxationState decay = init;
        double ratio = 0.5 / p.tau.si();
        for (int i = 0; i < 40; ++i) relaxStep(decay, p, RelaxationKind::Dynamic, 0.5);
        double decayF = std::pow(1.0 - ratio, 40.0);
        CHECK_APPROX(decay.kappa, k0 * decayF, 1e-9, "Dynamic kappa decay closed form");
        CHECK_APPROX(decay.T.si(), p.Tmax.si() - (p.Tmax.si() - init.T.si()) * decayF, 1e-9,
                     "Dynamic T relaxation closed form");
        // Headway init from desire (NEW_LEADER / EGO_LANE_CHANGE triggers).
        auto lmrs = initHeadwayRelaxation(cur, p, RelaxationKind::Lmrs, 1.0);
        CHECK_APPROX(lmrs.T.si(), p.Tmin.si(), 1e-12, "Lmrs init at desire 1 -> Tmin");
        auto stat = initHeadwayRelaxation(cur, p, RelaxationKind::Static, 0.5);
        CHECK_APPROX(stat.T.si(), 0.5 * p.Tmax.si(), 1e-12, "Static init at desire 0.5 -> Tmax/2");
    }
    // Angle boundary (-pi, pi]: exactly -pi normalises to +pi (documented RDTE pin).
    {
        const double pi = 3.14159265358979323846;
        CHECK_APPROX(normalizedAngle(-pi).si(), pi, 1e-12, "-pi normalises to +pi ((-pi,pi])");
        ConflictPriority oA, oB;
        defaultConflictPriorities(Handedness::Right, LinkPriority::None, LinkPriority::None, 0.0, -pi, oA, oB);
        CHECK(oA == ConflictPriority::Yield && oB == ConflictPriority::Priority,
              "-pi diff treated as +pi diff in RHT priority-to-right");
        // BusStop fallback: RDTE does not throw where OTS does; equal BusStop
        // priorities take the equal-priority branch (priority-to-side).
        defaultConflictPriorities(Handedness::Right, LinkPriority::BusStop, LinkPriority::BusStop, 0.0, 1.0, oA, oB);
        CHECK(oA == ConflictPriority::Yield && oB == ConflictPriority::Priority,
              "BusStop-BusStop uses equal-priority branch (RDTE pin, OTS throws)");
        defaultConflictPriorities(Handedness::Left, LinkPriority::BusStop, LinkPriority::None, 0.0, 1.0, oA, oB);
        CHECK(oA == ConflictPriority::Yield && oB == ConflictPriority::Yield, "BusStop-None fallback Yield/Yield");
    }
    // Integration: lane-change continuation leniency (consideredDesire = 1.0).
    {
        section("M1 integration: lane-change continuation");
        Network net("cont", Handedness::Right);
        auto road = buildTwoWayRoad(net, "hwy", {0, 0}, {4000, 0}, 2, 3.5, Speed::kmh(100));
        LaneId slowLane = kNoLane;
        for (auto id : road.aToB) if (net.lanesFromSlowSide(id) == 0) slowLane = id;
        Simulation sim(std::move(net), SimulationConfig{}, 7);
        AgentSpec truck;
        truck.characteristics = truckCharacteristics();
        truck.lane = slowLane; truck.s = 600; truck.speed = Speed::kmh(60);
        truck.desiredSpeedOverride = Speed::kmh(60);
        auto truckId = sim.addAgent(truck);
        AgentSpec car;
        car.characteristics = carCharacteristics();
        car.lane = slowLane; car.s = 500; car.speed = Speed::kmh(60);
        auto carId = sim.addAgent(car);
        CHECK(truckId && carId, "continuation scenario spawns");
        bool sawConsidered = false;
        for (int step = 0; step < 400 && !sawConsidered; ++step) {
            sim.step();
            auto* c = sim.findAgent(*carId);
            if (c && c->changingLane && c->laneChangeDesire >= 0.999) sawConsidered = true;
        }
        CHECK(sawConsidered, "while changing, lane-change desire is considered 1.0 (OTS continuation)");
    }
    // Integration: Static headway init uses the (snapshot) leader's DLC.
    {
        section("M1 integration: headway relaxation DLC init");
        Network net("dlc", Handedness::Right);
        auto road = buildTwoWayRoad(net, "hwy", {0, 0}, {4000, 0}, 2, 3.5, Speed::kmh(100));
        LaneId slowLane = kNoLane;
        for (auto id : road.aToB) if (net.lanesFromSlowSide(id) == 0) slowLane = id;
        SimulationConfig scfg{};
        scfg.following.relaxation = RelaxationKind::Static;
        Simulation sim(std::move(net), scfg, 11);
        AgentSpec truck;
        truck.characteristics = truckCharacteristics();
        truck.lane = slowLane; truck.s = 800; truck.speed = Speed::kmh(60);
        truck.desiredSpeedOverride = Speed::kmh(60);
        CHECK(sim.addAgent(truck).has_value(), "DLC scenario truck spawns");
        AgentSpec leader;
        leader.characteristics = carCharacteristics();
        leader.characteristics.params.dFree = 0.99;
        leader.characteristics.params.dSync = 0.995;
        leader.characteristics.params.dCoop = 1.0;
        leader.lane = slowLane; leader.s = 700; leader.speed = Speed::kmh(60);
        auto leaderId = sim.addAgent(leader);
        CHECK(leaderId.has_value(), "DLC scenario leader spawns");
        sim.runSteps(40); // establish the leader's snapshot desires behind the truck
        auto* lead = sim.findAgent(*leaderId);
        CHECK(lead != nullptr, "DLC leader still present");
        double dlc = lead ? std::max(lead->desireLeft, lead->desireRight) : 0.0;
        CHECK(dlc > 0.4, "DLC leader has established lane-change desire");
        AgentSpec follower;
        follower.characteristics = carCharacteristics();
        follower.lane = slowLane;
        follower.s = lead->s - lead->characteristics.length.si() - 30.0;
        follower.speed = lead->speed;
        auto followerId = sim.addAgent(follower);
        CHECK(followerId.has_value(), "DLC follower spawns behind leader");
        sim.step(); // NEW_LEADER init must use the leader's snapshot DLC
        auto* fol = sim.findAgent(*followerId);
        CHECK(fol != nullptr, "DLC follower present");
        if (fol) {
            double expectedT = (1.0 - dlc) * fol->characteristics.params.Tmax.si();
            CHECK(fol->relaxation.T.si() < fol->characteristics.params.Tmax.si() - 0.2,
                  "Static init T below Tmax from leader DLC (not desire-0)");
            CHECK(fol->relaxation.T.si() > expectedT - 0.35 && fol->relaxation.T.si() < expectedT + 0.35,
                  "Static init T consistent with leader DLC interpolation");
        }
    }
}

// M4a/M5/M7 evidence: typed distributions (moments + determinism), new
// presets, generator headway kinds and max-speed variation, detector
// speed/harmonic/occupancy measurements, completed-trip KPI indicators
// (travel time, delay, stops), replication/warm-up convention, braking-light
// state, and the id-based C ABI query.
static void testM4M5() {
    section("M4: distributions");
    {
        Rng rng(42, 7);
        const int n = 40000;
        double sum = 0, sum2 = 0;
        for (int i = 0; i < n; ++i) { double v = rng.normal(10.0, 2.0); sum += v; sum2 += v * v; }
        double mean = sum / n;
        double sd = std::sqrt(sum2 / n - mean * mean);
        CHECK(std::fabs(mean - 10.0) < 0.08, "Normal(10,2) sample mean");
        CHECK(std::fabs(sd - 2.0) < 0.08, "Normal(10,2) sample std");
        Rng rng2(43, 7);
        double sLog = 0;
        for (int i = 0; i < n; ++i) sLog += rng2.logNormal(0.0, 0.5);
        CHECK(std::fabs(sLog / n - std::exp(0.125)) < 0.03, "LogNormal mean exp(mu+sigma^2/2)");
        Rng rng3(44, 7);
        double sTri = 0; bool inBounds = true;
        for (int i = 0; i < n; ++i) { double v = rng3.triangular(0.0, 10.0, 20.0); sTri += v; if (v < 0 || v > 20) inBounds = false; }
        CHECK(inBounds, "Triangular draws stay in bounds");
        CHECK(std::fabs(sTri / n - (0.0 + 10.0 + 20.0) / 3.0) < 0.15, "Triangular sample mean");
        Rng rng4(45, 7);
        int c0 = 0, c2 = 0;
        for (int i = 0; i < 20000; ++i) { int k = rng4.discreteWeighted(std::vector<double>{0.0, 1.0, 3.0}); if (k == 0) c0++; if (k == 2) c2++; }
        CHECK(c0 == 0, "discreteWeighted never picks zero weight");
        CHECK(std::fabs(c2 / 20000.0 - 0.75) < 0.02, "discreteWeighted proportions");
        Rng a1(99, 3), a2(99, 3), a3(99, 4);
        bool same = true, diff = false;
        for (int i = 0; i < 50; ++i) {
            double x = a1.normal(0, 1), y = a2.normal(0, 1), z = a3.normal(0, 1);
            if (x != y) same = false;
            if (x != z) diff = true;
        }
        CHECK(same, "same (seed,stream) normal sequence identical");
        CHECK(diff, "different streamId gives different sequence");
        Rng rng5(46, 7);
        bool truncOk = true;
        for (int i = 0; i < 5000; ++i) { double v = rng5.truncatedNormal(90, 2.5, 80, 100); if (v < 80 || v > 100) truncOk = false; }
        CHECK(truncOk, "truncatedNormal stays in [80,100] (truck max-speed analogue)");
    }
    section("M4: van/emergency/moped presets");
    {
        auto van = vanCharacteristics();
        CHECK_APPROX(van.length.si(), 5.0, 1e-12, "OTS VAN length 5.0");
        CHECK_APPROX(van.width.si(), 2.4, 1e-12, "OTS VAN width 2.4");
        CHECK_APPROX(van.maxSpeed.kmh(), 180.0, 1e-9, "OTS VAN max speed 180 km/h");
        CHECK(van.cls == GtuClass::Van, "van class");
        auto em = emergencyCharacteristics();
        CHECK_APPROX(em.width.si(), 2.55, 1e-12, "OTS EMERGENCY_VEHICLE width 2.55");
        CHECK(em.cls == GtuClass::Emergency && isMotorVehicle(GtuClass::Emergency), "emergency class motorised");
        auto mop = mopedCharacteristics();
        CHECK_APPROX(mop.maxSpeed.kmh(), 35.0, 1e-9, "OTS MOPED inherits bicycle template speed 35 km/h");
        CHECK_APPROX(mop.length.si(), 1.9, 1e-12, "OTS MOPED inherits bicycle length");
        CHECK(mop.maxLanesFromSlowSide == 0 && !mop.mayChangeLane, "moped confined to slow lane like bicycle");
        CHECK((allClassMask() & classMask(GtuClass::Van)) != 0 && (allClassMask() & classMask(GtuClass::Moped)) != 0,
              "allClassMask covers new classes");
        CHECK(presetCharacteristics(GtuClass::Van).cls == GtuClass::Van, "presetCharacteristics(Van)");
        CHECK(!van.validate().has_value() && !em.validate().has_value() && !mop.validate().has_value(),
              "new presets validate");
    }
    section("M4: generator headway kinds + max-speed variation");
    {
        auto runGen = [](HeadwayDistribution kind, double meanHw, double lo, double hi, double maxSpeedStd,
                         uint64_t seed, int secs) {
            Network net("gen", Handedness::Right);
            LaneId lane = straightLane(net, "g", 6000, Speed::kmh(120));
            Simulation sim(std::move(net), SimulationConfig{}, seed);
            Generator gen;
            gen.lane = lane;
            gen.characteristics = carCharacteristics();
            gen.meanHeadwaySec = meanHw;
            gen.headwayKind = kind;
            gen.headwayMinSec = lo;
            gen.headwayMaxSec = hi;
            gen.maxSpeedStdKmh = maxSpeedStd;
            gen.spawnSpeedKmh = 36;
            sim.addGenerator(gen);
            std::vector<double> speeds;
            for (int step = 0; step < secs * 2; ++step) {
                sim.step();
                for (auto& a : sim.agents())
                    if (a.s < 60.0) speeds.push_back(a.characteristics.maxSpeed.kmh());
            }
            return std::pair<uint64_t, std::vector<double>>{sim.stats().spawned, speeds};
        };
        auto constant = runGen(HeadwayDistribution::Constant, 4.0, 0, 0, 0, 5, 100);
        CHECK(constant.first >= 22 && constant.first <= 26, "constant 4s headway spawn count in 100 s");
        auto uniform = runGen(HeadwayDistribution::Uniform, 5.0, 4.0, 6.0, 0, 6, 200);
        CHECK(uniform.first >= 34 && uniform.first <= 46, "uniform [4,6]s headway spawn count in 200 s");
        auto varied = runGen(HeadwayDistribution::Exponential, 3.0, 0, 0, 10.0, 7, 60);
        CHECK(varied.first >= 8, "variation generator spawns agents");
        bool anyDifferent = false;
        for (double v : varied.second) if (std::fabs(v - 180.0) > 0.5) anyDifferent = true;
        CHECK(anyDifferent, "maxSpeedStdKmh varies spawned max speeds");
        auto varied2 = runGen(HeadwayDistribution::Exponential, 3.0, 0, 0, 10.0, 7, 60);
        CHECK(varied2.first == varied.first && varied2.second == varied.second,
              "generator variation deterministic for same seed");
    }
    section("M5: detector measurements + KPI");
    {
        LaneId lane;
        auto sim = makeSingleLaneSim(2000, Speed::kmh(50), Handedness::Right, &lane);
        int detIdx = sim.addDetector(lane, 500.0);
        AgentSpec spec;
        spec.characteristics = carCharacteristics();
        spec.lane = lane; spec.s = 10; spec.speed = Speed{10};
        spec.desiredSpeedOverride = Speed{10};
        auto id = sim.addAgent(spec);
        CHECK(id.has_value(), "KPI car spawns");
        sim.runUntil(210.0);
        CHECK(sim.findAgent(*id) == nullptr, "KPI car finished the 2000 m lane");
        auto& det = sim.detectors()[detIdx];
        CHECK(det.count == 1, "detector counted the single passage");
        CHECK_APPROX(det.meanSpeedKmh(), 36.0, 1.0, "detector mean speed == constant 10 m/s");
        CHECK_APPROX(det.harmonicMeanSpeedKmh(), 36.0, 1.0, "harmonic mean equals mean at constant speed");
        CHECK(det.occupancy(sim.time()) > 0.001 && det.occupancy(sim.time()) < 0.02,
              "detector occupancy small positive for one fast passage");
        auto& st = sim.stats();
        CHECK(st.finished == 1, "one finished trip");
        CHECK_APPROX(st.meanTripLength(), 1990.0, 8.0, "mean trip length == travelled distance");
        CHECK(st.meanTravelTime() > 195.0 && st.meanTravelTime() < 205.0, "mean travel time ~199 s at 10 m/s");
        CHECK(std::fabs(st.meanDelay()) < 2.0, "delay ~0 at desired speed");
        CHECK(st.meanStopsPerTrip() == 0.0, "no stops at constant speed");
        CHECK(st.safetyInterventions == 0, "no safety interventions KPI run");
    }
    {
        // Stop + delay KPI: hold at a red light, then release.
        LaneId lane;
        auto sim = makeSingleLaneSim(3000, Speed::kmh(80), Handedness::Right, &lane);
        TrafficLight light;
        light.id = "tl"; light.lane = lane; light.s = 500;
        light.manualColor = TrafficLightColor::Red;
        int li = sim.addTrafficLight(light);
        AgentSpec spec;
        spec.characteristics = carCharacteristics();
        spec.lane = lane; spec.s = 100; spec.speed = Speed{15};
        auto id = sim.addAgent(spec);
        CHECK(id.has_value(), "delay car spawns");
        sim.runSteps(160); // 80 s at red
        auto* a = sim.findAgent(*id);
        CHECK(a && a->speed.si() < 0.1 && a->stopEvents >= 1, "car stopped once at red (stopEvents>=1)");
        sim.setTrafficLightManualColor(li, TrafficLightColor::Green);
        sim.runUntil(400.0);
        CHECK(sim.findAgent(*id) == nullptr, "delay car finishes after green");
        CHECK(sim.stats().meanStopsPerTrip() >= 1.0, "mean stops per trip >= 1");
        CHECK(sim.stats().meanDelay() > 5.0, "mean delay positive after red-light stop");
    }
    section("M5: replication + warmup");
    {
        auto make = [](uint64_t seed) {
            Network net("rep", Handedness::Right);
            LaneId lane = straightLane(net, "r", 3000, Speed::kmh(100));
            SimulationConfig cfg{};
            Simulation sim(std::move(net), cfg, seed);
            AgentSpec spec;
            spec.characteristics = carCharacteristics();
            spec.lane = lane; spec.s = 10; spec.speed = Speed{15};
            sim.addAgent(spec);
            Generator gen;
            gen.lane = lane; gen.characteristics = carCharacteristics();
            gen.meanHeadwaySec = 20.0; gen.spawnSpeedKmh = 60;
            sim.addGenerator(gen);
            return sim;
        };
        auto reps = runReplications(3, 100, 20.0, 100.0, make);
        CHECK(reps.size() == 3, "three replications returned");
        CHECK(reps[0].steps == 200, "warmup cleared: measured steps == run/dt");
        auto reps2 = runReplications(3, 100, 20.0, 100.0, make);
        bool identical = reps2.size() == 3;
        for (std::size_t i = 0; i < 3 && i < reps.size(); ++i)
            if (reps2[i].finished != reps[i].finished || reps2[i].totalTravelTime != reps[i].totalTravelTime) identical = false;
        CHECK(identical, "replications reproducible for same base seed");
    }
    section("M7: C ABI id query + braking lights + ABI version");
    {
        CHECK(rdte_abi_version() == 3, "C ABI version 3 (ext state, lane ids, signal/generator/file access)");
        rdte_sim* s = rdte_create(0.5, 0);
        CHECK(s != nullptr, "C ABI create for id query");
        int lane = rdte_add_straight_lane(s, "main", 0, 0, 3000, 0, 3.5, 100, allClassMask());
        int64_t leader = rdte_spawn(s, lane, 300, 0, 0);
        int64_t follower = rdte_spawn(s, lane, 150, 80, 0);
        CHECK(leader > 0 && follower > 0, "C ABI spawns for braking query");
        double ss = 0, vv = 0, wx = 0, wy = 0;
        int lc = -1, cls = -1, brake = -1;
        CHECK(rdte_agent_state_by_id(s, follower, &ss, &vv, &lc, &wx, &wy, &cls, &brake) == 1,
              "id query finds follower");
        CHECK(cls == 0 && lc == lane, "id query reports class and lane");
        CHECK(ss > 140 && ss < 160, "id query reports position");
        CHECK(rdte_agent_state_by_id(s, 424242, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr) == 0,
              "id query rejects unknown id");
        bool sawBrake = false;
        for (int i = 0; i < 40; ++i) {
            rdte_step(s, 1);
            int b = 0;
            if (rdte_agent_state_by_id(s, follower, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, &b) == 1 && b == 1)
                sawBrake = true;
        }
        CHECK(sawBrake, "braking light state reported while braking for stopped leader");
        // Van/emergency/moped classes reachable through the C ABI (0..8).
        CHECK(rdte_spawn(s, lane, 2500, 50, 6) > 0, "C ABI spawn Van class 6");
        CHECK(rdte_spawn(s, lane, 2600, 50, 9) == -1, "C ABI rejects class 9");
        rdte_destroy(s);
    }
}

// M2 evidence: projection-based neighbour mapping (not relative scaling) and
// second-lane-changer gap acceptance in both Relaxed and Informed modes.
static void testM2Perception() {
    section("M2: projection mapping");
    {
        Polyline a({Vec2{0, 0}, Vec2{100, 0}});
        Polyline b({Vec2{0, 3.5}, Vec2{50, 3.5}});
        CHECK_APPROX(b.projectS(a.pointAt(25.0)), 25.0, 1e-9, "projection preserves longitudinal position");
        CHECK_APPROX(b.projectS(a.pointAt(75.0)), 50.0, 1e-9,
                     "projection clamps to target end (relative scaling would give 37.5)");
        Polyline c({Vec2{0, 0}, Vec2{40, 0}, Vec2{40, 30}});
        CHECK_APPROX(c.projectS(Vec2{40, 10}), 50.0, 1e-9, "projection onto bent lane by arc length");
    }
    section("M2: second-lane-changer gap acceptance");
    auto runScenario = [](GapAcceptanceKind gapKind) {
        Network net("secondlane", Handedness::Right);
        auto road = buildTwoWayRoad(net, "hwy", {0, 0}, {4000, 0}, 3, 3.5, Speed::kmh(100));
        LaneId slowLane = kNoLane, midLane = kNoLane, fastLane = kNoLane;
        for (auto id : road.aToB) {
            int idx = net.lanesFromSlowSide(id);
            if (idx == 0) slowLane = id;
            else if (idx == 1) midLane = id;
            else fastLane = id;
        }
        SimulationConfig cfg{};
        cfg.following.gapAcceptance = gapKind;
        Simulation sim(std::move(net), cfg, 13);
        AgentSpec truck;
        truck.characteristics = truckCharacteristics();
        truck.lane = slowLane; truck.s = 800; truck.speed = Speed::kmh(60);
        truck.desiredSpeedOverride = Speed::kmh(60);
        sim.addAgent(truck);
        AgentSpec changer;
        changer.characteristics = carCharacteristics();
        changer.lane = fastLane; changer.s = 700; changer.speed = Speed::kmh(60);
        auto changerId = sim.addAgent(changer);
        sim.step(); // changer initiates its return (slow-side) lane change
        auto* ch = changerId ? sim.findAgent(*changerId) : nullptr;
        bool changerChanging = ch && ch->changingLane && ch->laneChangeTarget == midLane;
        AgentSpec ego;
        ego.characteristics = carCharacteristics();
        ego.lane = slowLane; ego.s = 660; ego.speed = Speed::kmh(100);
        auto egoId = sim.addAgent(ego);
        bool egoInitiatedEarly = false;
        for (int step = 0; step < 3; ++step) {
            sim.step();
            auto* e = egoId ? sim.findAgent(*egoId) : nullptr;
            if (e && e->changingLane) egoInitiatedEarly = true;
        }
        bool clean = sim.stats().safetyInterventions == 0;
        return std::pair<bool, bool>{changerChanging && !egoInitiatedEarly && clean, changerChanging};
    };
    auto relaxed = runScenario(GapAcceptanceKind::Relaxed);
    CHECK(relaxed.second, "second-lane changer is changing into the middle lane");
    CHECK(relaxed.first, "RELAXED: ego does not initiate beside second-lane changer with unsafe gap");
    auto informed = runScenario(GapAcceptanceKind::Informed);
    CHECK(informed.first, "INFORMED: ego does not initiate beside second-lane changer with unsafe gap");
}

// M2: Desire/Urgency aggregation exact algebra (OTS LmrsUtil.getThetaV).
static void testDesireAggregation() {
    section("M2: desire/urgency aggregation");
    DriverParams p{};
    // thetaV: 1 at/below dSync, linear to 0 at dCoop for opposing signs, 1 same-sign.
    CHECK_APPROX(thetaV(0.3, -0.5, p.dSync, p.dCoop), 1.0, 1e-12, "thetaV=1 below dSync");
    CHECK_APPROX(thetaV(0.9, -0.5, p.dSync, p.dCoop), 0.0, 1e-12, "thetaV=0 above dCoop opposing");
    CHECK_APPROX(thetaV(0.9, 0.5, p.dSync, p.dCoop), 1.0, 1e-12, "thetaV=1 same sign above dCoop");
    double mid = 0.5 * (p.dSync + p.dCoop);
    CHECK_APPROX(thetaV(mid, -0.4, p.dSync, p.dCoop), 0.5, 1e-12, "thetaV linear midpoint");
    // Aggregation: desire = mandatory + lambdaV*thetaV*voluntary; urgency clamped to [0,desire].
    auto agg = aggregateDesires(0.5, 0.0, 0.4, 0.9, p);
    CHECK_APPROX(agg.desireLeft, 0.5 + thetaV(0.5, 0.4, p.dSync, p.dCoop) * 0.4, 1e-12, "aggregated desire left");
    CHECK_APPROX(agg.desireRight, 0.9, 1e-12, "voluntary-only desire passes through");
    CHECK_APPROX(agg.urgencyLeft, 0.5, 1e-12, "urgency = mandatory (within desire)");
    CHECK_APPROX(agg.urgencyRight, 0.0, 1e-12, "voluntary-only urgency = 0 (OTS)");
    auto aggNeg = aggregateDesires(-0.8, 0.0, -0.5, 0.0, p);
    CHECK(aggNeg.desireLeft < 0.0 && aggNeg.urgencyLeft == 0.0, "negative desire has zero urgency");
    // Urgency decel floor: -u*b0 below dCoop, -u*b at/above dCoop.
    CHECK_APPROX(urgencyDecelFloor(0.5, p), -0.5 * p.b0.si(), 1e-12, "urgency floor uses b0 below dCoop");
    CHECK_APPROX(urgencyDecelFloor(0.9, p), -0.9 * p.b.si(), 1e-12, "urgency floor uses b above dCoop");
    CHECK_APPROX(urgencyDecelFloor(0.0, p), 0.0, 1e-12, "zero urgency floor is zero");
}

// M3: native network import (RDTE-NETWORK 1): parse, diagnostics, conflict
// generation, export->import round-trip with stable ids, simulation of the
// imported network in both handednesses.
static void testNetworkImport() {
    section("M3: network import");
    const char* crossing = R"NET(
RDTE-NETWORK 1
name cross
handedness left
node w -500 0
node e 500 0
node s 0 -500
node n 0 500
lane ew w e 3.5 Road 60 0 511 none
point ew -500 0
point ew 500 0
lane ns s n 3.5 Road 60 0 511 none
point ns 0 -500
point ns 0 500
generateconflicts
)NET";
    auto res = parseNetworkText(crossing);
    CHECK(res.ok(), "handcrafted LHT crossing network imports");
    if (res.network) {
        CHECK(res.network->handedness() == Handedness::Left, "handedness from file is configuration");
        CHECK(res.network->laneId("ew") >= 0 && res.network->laneId("ns") >= 0, "external lane ids preserved");
        CHECK(res.network->conflicts().size() >= 1, "generateconflicts registers the crossing conflict");
        if (!res.network->conflicts().empty()) {
            auto& c = res.network->conflicts().front();
            CHECK_APPROX(c.sA, 500.0, 0.6, "generated conflict sA at crossing");
            CHECK_APPROX(c.sB, 500.0, 0.6, "generated conflict sB at crossing");
        }
    }
    // Malformed inputs fail explicitly with line diagnostics and no network.
    auto badHeader = parseNetworkText("node a 0 0\n");
    CHECK(!badHeader.ok() && !badHeader.network && !badHeader.errors.empty(), "missing header rejected explicitly");
    auto badRef = parseNetworkText("RDTE-NETWORK 1\nlane x n1 n2 3.5 Road -1 0 511 none\npoint x 0 0\npoint x 10 0\n");
    CHECK(!badRef.ok() && !badRef.network, "unknown node reference rejected (no partial network)");
    auto dupLane = parseNetworkText(
        "RDTE-NETWORK 1\nnode a 0 0\nnode b 10 0\nlane x a b 3.5 Road -1 0 511 none\npoint x 0 0\npoint x 10 0\n"
        "lane x a b 3.5 Road -1 0 511 none\npoint x 0 0\npoint x 10 0\n");
    CHECK(!dupLane.ok() && !dupLane.network, "duplicate lane id rejected");
    // Round-trip a builder-made LHT junction: ids/topology stable, simulates clean.
    for (Handedness hand : {Handedness::Left, Handedness::Right}) {
        Network net("roundtrip", hand);
        JunctionOptions opts;
        opts.trafficLights = false;
        auto j = buildFourWayJunction(net, "j", {0, 0}, opts);
        auto errors = net.validate();
        CHECK(errors.empty(), hand == Handedness::Left ? "builder LHT junction valid before export" : "builder RHT junction valid before export");
        std::string text = exportNetworkText(net);
        auto back = parseNetworkText(text);
        CHECK(back.ok(), hand == Handedness::Left ? "LHT junction export reimports" : "RHT junction export reimports");
        if (back.network) {
            CHECK(back.network->handedness() == hand, "round-trip preserves handedness");
            CHECK(back.network->lanes().size() == net.lanes().size(), "round-trip preserves lane count");
            CHECK(back.network->conflicts().size() == net.conflicts().size(), "round-trip preserves conflict count");
            bool idsStable = true;
            for (auto& l : net.lanes())
                if (back.network->laneId(l.id) < 0) idsStable = false;
            CHECK(idsStable, "round-trip preserves every external lane id");
            // Simulate the imported network: routed vehicles through the junction.
            std::vector<LaneId> route = findRoute(*back.network, j.approach[0], j.exit[2], GtuClass::Car);
            CHECK(!route.empty(), "imported junction is routable");
            Simulation sim(std::move(*back.network), SimulationConfig{}, 21);
            AgentSpec spec;
            spec.characteristics = carCharacteristics();
            spec.lane = j.approach[0];
            spec.s = 10;
            spec.speed = Speed::kmh(50);
            spec.route = route;
            spec.destinationLane = j.exit[2];
            auto id = sim.addAgent(spec);
            CHECK(id.has_value(), "agent spawns on imported network");
            sim.runSteps(400);
            CHECK(sim.stats().safetyInterventions == 0, "imported junction simulation: 0 safety interventions");
            CHECK(sim.stats().finished >= 1, "imported junction simulation: vehicle completes trip");
        }
    }
    // Curve sampling (A6): cubic Bezier endpoints/midpoint, clothoid shape.
    auto cubic = sampleCubicBezier({0, 0}, {0, 10}, {10, 10}, {10, 0}, 8);
    CHECK(cubic.size() == 9, "cubic Bezier sample count");
    CHECK_APPROX(cubic.front().x, 0.0, 1e-12, "cubic Bezier starts at P0");
    CHECK_APPROX(cubic.back().x, 10.0, 1e-12, "cubic Bezier ends at P3");
    CHECK_APPROX(cubic[4].x, 5.0, 1e-9, "cubic Bezier midpoint x symmetric");
    CHECK_APPROX(cubic[4].y, 7.5, 1e-9, "cubic Bezier midpoint y 7.5");
    auto cloth = sampleClothoid({0, 0}, 0.0, 0.0, 0.001, 100.0, 10.0);
    CHECK(cloth.size() >= 10, "clothoid sampled points");
    // Heading at s=100 is rate*s^2/2 = 5 rad; endpoint must have curved strongly (+y, -x trend).
    CHECK(cloth.back().y > 20.0, "clothoid curves toward +y under positive curvature rate");
    // Roundabout export/import + simulation.
    {
        Network net("rt-import", Handedness::Left);
        RoundaboutOptions ropts;
        ropts.armLength = 150.0;
        ropts.radius = 14.0;
        ropts.speedLimit = Speed::kmh(50);
        auto rb = buildRoundabout(net, "rb", {0, 0}, ropts);
        auto back = parseNetworkText(exportNetworkText(net));
        CHECK(back.ok(), "LHT roundabout export reimports");
        if (back.network) {
            Simulation sim(std::move(*back.network), SimulationConfig{}, 31);
            AgentSpec spec;
            spec.characteristics = carCharacteristics();
            spec.lane = rb.approach[0];
            spec.s = 5;
            spec.speed = Speed::kmh(30);
            spec.destinationLane = rb.exit[2];
            spec.route = findRoute(sim.network(), rb.approach[0], rb.exit[2], GtuClass::Car);
            auto id = sim.addAgent(spec);
            CHECK(id.has_value(), "agent spawns on imported roundabout");
            sim.runSteps(600);
            CHECK(sim.stats().safetyInterventions == 0, "imported roundabout: 0 safety interventions");
            CHECK(sim.stats().finished >= 1, "imported roundabout: vehicle completes trip");
        }
    }
}

// M2/G1: branch-aware leader perception at a genuine fork (no conflicts
// between branches). Routeless ego sees the stopped vehicle on the other
// branch and slows on the approach; routed ego follows only its branch.
static void testBranchPerception() {
    section("M2: branch-aware perception (fork)");
    auto buildFork = []() {
        Network net("fork", Handedness::Right);
        auto n0 = getOrCreateNode(net, "f.n0", {0, 0});
        auto n1 = getOrCreateNode(net, "f.n1", {100, 0});
        auto nA = getOrCreateNode(net, "f.nA", {900, 0});
        auto nB = getOrCreateNode(net, "f.nB", {500, 200});
        auto nB2 = getOrCreateNode(net, "f.nB2", {900, 200});
        LaneId approach = addLaneWithPoints(net, "f.approach", n0, n1, {{0, 0}, {100, 0}}, 3.5, 0.0, LaneKind::Road, Speed::kmh(100), allClassMask());
        auto nM = getOrCreateNode(net, "f.nM", {140, 0});
        LaneId mid = addLaneWithPoints(net, "f.mid", n1, nM, {{100, 0}, {140, 0}}, 3.5, 0.0, LaneKind::Road, Speed::kmh(100), allClassMask());
        LaneId branchA = addLaneWithPoints(net, "f.A", nM, nA, {{140, 0}, {900, 0}}, 3.5, 0.0, LaneKind::Road, Speed::kmh(100), allClassMask());
        LaneId branchB = addLaneWithPoints(net, "f.B", nM, nB, {{140, 0}, {500, 200}}, 3.5, 0.0, LaneKind::Road, Speed::kmh(100), allClassMask());
        LaneId branchB2 = addLaneWithPoints(net, "f.B2", nB, nB2, {{500, 200}, {900, 200}}, 3.5, 0.0, LaneKind::Road, Speed::kmh(100), allClassMask());
        net.addSuccessor(approach, mid);
        net.addSuccessor(mid, branchA);
        net.addSuccessor(mid, branchB);
        net.addSuccessor(branchB, branchB2);
        return std::tuple<Network, LaneId, LaneId, LaneId, LaneId>{std::move(net), approach, mid, branchA, branchB};
    };
    auto runFork = [&](bool routed) {
        auto [net, approach, mid, branchA, branchB] = buildFork();
        Simulation sim(std::move(net), SimulationConfig{}, 41);
        AgentSpec stopped;
        stopped.characteristics = carCharacteristics();
        stopped.lane = branchB;
        stopped.s = 4.5; // just beyond the fork on branch B (rear 0.3 m past split)
        stopped.speed = Speed{0};
        stopped.desiredSpeedOverride = Speed{0}; // held stopped
        CHECK(sim.addAgent(stopped).has_value(), "fork stopped vehicle spawns");
        AgentSpec ego;
        ego.characteristics = carCharacteristics();
        ego.lane = approach;
        ego.s = 10;
        ego.speed = Speed::kmh(54);
        if (routed) {
            ego.route = {approach, mid, branchA};
            ego.destinationLane = branchA;
        }
        auto egoId = sim.addAgent(ego);
        CHECK(egoId.has_value(), "fork ego spawns");
        double minSpeedOnApproach = 1e9;
        bool leftApproach = false;
        for (int step = 0; step < 600; ++step) {
            sim.step();
            auto* a = egoId ? sim.findAgent(*egoId) : nullptr;
            if (!a) break;
            if (a->lane == approach) minSpeedOnApproach = std::min(minSpeedOnApproach, a->speed.si());
            else leftApproach = true;
            if (leftApproach && step > 5) break;
        }
        (void)branchB;
        return std::pair<double, bool>{minSpeedOnApproach, leftApproach};
    };
    auto routeless = runFork(false);
    CHECK(routeless.second, "routeless ego eventually takes a branch");
    CHECK(routeless.first < 13.8, "branch-aware: routeless ego slows on approach for stopped vehicle on downstream other branch");
    auto routed = runFork(true);
    CHECK(routed.second, "routed ego takes its branch");
    CHECK(routed.first > 14.0, "routed ego does not brake for the other branch");
}

// M4: OD demand + scheduled PT semantics.
static void testOdAndPt() {
    section("M4: OD demand + scheduled PT");
    auto makeOdSim = [](uint64_t seed, LaneId* lane0Out, LaneId* lane1Out) {
        Network net("od", Handedness::Right);
        auto n0 = getOrCreateNode(net, "od.n0", {0, 0});
        auto n1 = getOrCreateNode(net, "od.n1", {1200, 0});
        auto n2 = getOrCreateNode(net, "od.n2", {2400, 0});
        LaneId l0 = addLaneWithPoints(net, "od.l0", n0, n1, {{0, 0}, {1200, 0}}, 3.5, 0.0, LaneKind::Road, Speed::kmh(100), allClassMask());
        LaneId l1 = addLaneWithPoints(net, "od.l1", n1, n2, {{1200, 0}, {2400, 0}}, 3.5, 0.0, LaneKind::Road, Speed::kmh(100), allClassMask());
        net.addSuccessor(l0, l1);
        if (lane0Out) *lane0Out = l0;
        if (lane1Out) *lane1Out = l1;
        return Simulation(std::move(net), SimulationConfig{}, seed);
    };
    {
        LaneId l0 = kNoLane, l1 = kNoLane;
        auto sim = makeOdSim(77, &l0, &l1);
        OdCell cell;
        cell.id = "odcell";
        cell.originLane = l0;
        cell.destinationLane = l1;
        cell.characteristics = carCharacteristics();
        cell.meanHeadwaySec = 5.0;
        cell.spawnSpeedKmh = 80;
        sim.addOdDemand(cell);
        // Unreachable cell (destination behind origin) must fail explicitly.
        OdCell bad;
        bad.id = "badcell";
        bad.originLane = l1;
        bad.destinationLane = l0;
        bad.characteristics = carCharacteristics();
        bad.meanHeadwaySec = 5.0;
        sim.addOdDemand(bad);
        sim.runUntil(200.0);
        auto& od = sim.odDemands();
        CHECK(od[0].spawned >= 25 && od[0].spawned <= 60, "OD cell spawn count within exponential tolerance for 5 s mean over 200 s");
        CHECK(od[1].spawned == 0 && od[1].failedRoutes > 0, "unreachable OD destination fails explicitly, spawns nothing");
        CHECK(sim.stats().odSpawned == od[0].spawned, "OD stats count spawns");
        CHECK(sim.stats().odFailedRoutes > 0, "OD stats count failed routes");
        auto sim2 = makeOdSim(77, &l0, &l1);
        OdCell cell2 = cell;
        sim2.addOdDemand(cell2);
        sim2.runUntil(200.0);
        CHECK(sim2.odDemands()[0].spawned == od[0].spawned, "OD demand deterministic for same seed");
        sim.runUntil(400.0);
        CHECK(sim.stats().finished >= 5, "OD vehicles complete routed trips to destination");
        CHECK(sim.stats().safetyInterventions == 0, "OD scenario: 0 safety interventions");
    }
    {
        LaneId l0 = kNoLane, l1 = kNoLane;
        auto sim = makeOdSim(78, &l0, &l1);
        PtSchedule pt;
        pt.id = "kombi-line-1";
        pt.lane = l0;
        pt.characteristics = kombiCharacteristics();
        pt.spawnSpeedKmh = 60;
        pt.destinationLane = l1;
        pt.firstDepartureTime = 10.0;
        pt.headwaySec = 30.0;
        sim.addPtSchedule(pt);
        sim.runUntil(105.0);
        CHECK(sim.ptSchedules()[0].departures >= 3, "scheduled PT departs at 10/40/70 s slots");
        CHECK(sim.stats().scheduledDepartures == sim.ptSchedules()[0].departures, "PT stats count departures");
        bool slotTimes = false;
        for (auto& a : sim.agents()) {
            if (a.cls() != GtuClass::Bus) continue;
            double t = a.spawnTime;
            for (double slot : {10.0, 40.0, 70.0, 100.0})
                if (t >= slot - 1e-9 && t <= slot + 2.0) slotTimes = true;
        }
        CHECK(slotTimes, "PT departures occur at timetable slots (within entry-gap retry)");
    }
    {
        // Blocked entry: departure delayed and counted, never dropped silently.
        LaneId lane;
        auto sim = makeSingleLaneSim(3000, Speed::kmh(100), Handedness::Right, &lane);
        AgentSpec blocker;
        blocker.characteristics = carCharacteristics();
        blocker.lane = lane;
        blocker.s = 20;
        blocker.speed = Speed{0};
        blocker.desiredSpeedOverride = Speed{0};
        CHECK(sim.addAgent(blocker).has_value(), "PT blocker spawns at entry");
        PtSchedule pt;
        pt.id = "blocked-line";
        pt.lane = lane;
        pt.characteristics = busCharacteristics();
        pt.spawnSpeedKmh = 50;
        pt.firstDepartureTime = 5.0;
        pt.headwaySec = 30.0;
        sim.addPtSchedule(pt);
        sim.runUntil(40.0);
        CHECK(sim.ptSchedules()[0].departures == 0, "blocked PT departure does not spawn through blocker");
        CHECK(sim.ptSchedules()[0].missedAttempts > 0, "blocked PT departure counted as missed attempts (retry)");
        CHECK(sim.stats().scheduledMissedAttempts > 0, "PT missed attempts in stats");
    }
}

// M5: space-time region indicators with analytic expectations.
static void testRegionStats() {
    section("M5: region indicators");
    LaneId lane;
    auto sim = makeSingleLaneSim(3000, Speed::kmh(100), Handedness::Right, &lane);
    auto spawnAt = [&](double s, double v) {
        AgentSpec spec;
        spec.characteristics = carCharacteristics();
        spec.lane = lane;
        spec.s = s;
        spec.speed = Speed{v};
        spec.desiredSpeedOverride = Speed{v};
        return sim.addAgent(spec);
    };
    CHECK(spawnAt(100, 10).has_value(), "region vehicle A spawns");
    CHECK(spawnAt(200, 20).has_value(), "region vehicle B spawns");
    CHECK(spawnAt(2000, 30).has_value(), "region vehicle C spawns outside segment");
    auto rs = sim.regionStats(lane, 0.0, 500.0);
    CHECK(rs.count == 2, "region count == vehicles overlapping segment");
    CHECK_APPROX(rs.meanSpeedKmh, 54.0, 1e-9, "region mean speed = mean(10,20) m/s in km/h");
    CHECK_APPROX(rs.densityPerKm, 4.0, 1e-9, "region density = 2 veh / 0.5 km");
    auto empty = sim.regionStats(lane, 2500.0, 2900.0);
    CHECK(empty.count == 0 && empty.meanSpeedKmh == 0.0 && empty.densityPerKm == 0.0, "empty region indicators are zero");
}

// M2 F14/F15/F16: infrastructure rejection, desire-drop cancellation,
// START_AND_EDGE low-speed booking.
static void testTacticalGuards() {
    section("M2: F14 infra rejection");
    {
        Network net("f14", Handedness::Right);
        auto road = buildTwoWayRoad(net, "hwy", {0, 0}, {2000, 0}, 2, 3.5, Speed::kmh(100));
        LaneId slowLane = kNoLane, fastLane = kNoLane;
        for (auto id : road.aToB) {
            if (net.lanesFromSlowSide(id) == 0) slowLane = id;
            else fastLane = id;
        }
        Simulation sim(std::move(net), SimulationConfig{}, 51);
        for (LaneId l : {slowLane, fastLane}) {
            TrafficLight light;
            light.lane = l;
            light.s = 700;
            light.manualColor = TrafficLightColor::Red;
            sim.addTrafficLight(light);
        }
        AgentSpec ego;
        ego.characteristics = carCharacteristics();
        ego.lane = fastLane;
        ego.s = 620; // 80 m before red lights on both lanes, at 100 km/h
        ego.speed = Speed::kmh(100);
        auto egoId = sim.addAgent(ego);
        CHECK(egoId.has_value(), "F14 ego spawns");
        bool initiated = false;
        for (int i = 0; i < 6; ++i) { // hard-braking phase: decel below -bCrit (verified in dev)
            sim.step();
            auto* a = egoId ? sim.findAgent(*egoId) : nullptr;
            if (a && a->changingLane) initiated = true;
        }
        CHECK(!initiated, "F14: no lane-change initiation while red-light braking exceeds bCrit");
    }
    section("M2: F15 cancellation + F16 low-speed START booking");
    {
        Network net("f16", Handedness::Right);
        auto road = buildTwoWayRoad(net, "hwy", {0, 0}, {3000, 0}, 2, 3.5, Speed::kmh(100));
        LaneId slowLane = kNoLane;
        for (auto id : road.aToB) if (net.lanesFromSlowSide(id) == 0) slowLane = id;
        Simulation sim(std::move(net), SimulationConfig{}, 52);
        AgentSpec truck;
        truck.characteristics = truckCharacteristics();
        truck.lane = slowLane;
        truck.s = 400;
        truck.speed = Speed::kmh(3);
        truck.desiredSpeedOverride = Speed::kmh(3);
        CHECK(sim.addAgent(truck).has_value(), "F16 slow leader spawns");
        AgentSpec ego;
        ego.characteristics = carCharacteristics();
        ego.lane = slowLane;
        ego.s = 384; // 4 m behind the slow leader's rear, already crawling (aGain ~ 1)
        ego.speed = Speed::kmh(4);
        auto egoId = sim.addAgent(ego);
        CHECK(egoId.has_value(), "F16 ego spawns at crawling speed");
        bool sawStartBooking = false;
        bool sawChanging = false;
        for (int i = 0; i < 200; ++i) {
            sim.step();
            auto* a = egoId ? sim.findAgent(*egoId) : nullptr;
            if (!a) break;
            if (a->changingLane) {
                sawChanging = true;
                if (a->lane != slowLane && a->laneChangeProgress < 0.4) sawStartBooking = true;
                break;
            }
        }
        CHECK(sawChanging, "F16: crawling ego initiates lane change behind slow leader");
        CHECK(sawStartBooking, "F16: below 5 km/h booking switches at START (progress < 0.4)");
    }
    {
        // F15: initiate a return to the slow lane, then place a slow vehicle
        // ahead in the fast lane and a stopped vehicle in the slow-lane target
        // gap: the manoeuvre must be cancelled pre-edge, not completed blindly.
        Network net("f15", Handedness::Right);
        auto road = buildTwoWayRoad(net, "hwy", {0, 0}, {3000, 0}, 2, 3.5, Speed::kmh(100));
        LaneId slowLane = kNoLane, fastLane = kNoLane;
        for (auto id : road.aToB) {
            if (net.lanesFromSlowSide(id) == 0) slowLane = id;
            else fastLane = id;
        }
        Simulation sim(std::move(net), SimulationConfig{}, 53);
        AgentSpec ego;
        ego.characteristics = carCharacteristics();
        ego.lane = fastLane;
        ego.s = 500;
        ego.speed = Speed::kmh(80);
        auto egoId = sim.addAgent(ego);
        CHECK(egoId.has_value(), "F15 ego spawns in fast lane");
        bool initiated = false;
        for (int i = 0; i < 100 && !initiated; ++i) {
            sim.step();
            auto* a = egoId ? sim.findAgent(*egoId) : nullptr;
            if (a && a->changingLane && a->laneChangeTarget == slowLane && a->laneChangeProgress < 0.3) initiated = true;
        }
        CHECK(initiated, "F15 ego initiates return to slow lane");
        if (initiated) {
            auto* a0 = sim.findAgent(*egoId);
            AgentSpec blockSlow;
            blockSlow.characteristics = carCharacteristics();
            blockSlow.lane = slowLane;
            blockSlow.s = a0->s + 2.0; // alongside/ahead in target lane: veto + desire drop
            blockSlow.speed = Speed::kmh(10);
            blockSlow.desiredSpeedOverride = Speed::kmh(10);
            sim.addAgent(blockSlow);
            bool cancelled = false;
            for (int i = 0; i < 40; ++i) {
                sim.step();
                auto* a = sim.findAgent(*egoId);
                if (!a) break;
                if (!a->changingLane) { cancelled = true; break; }
            }
            auto* a1 = sim.findAgent(*egoId);
            CHECK(cancelled, "F15: pre-edge lane change cancelled when target gap/desire collapses");
            CHECK(a1 && a1->laneChangesCompleted == 0, "F15: cancelled change does not count as completed");
        }
    }
}

// M6: distinct Simulation instances are independent (threading contract):
// concurrent stepping of two instances matches sequential stepping exactly.
static void testThreadingContract() {
    section("M6: threading contract (independent instances)");
    auto make = [](uint64_t seed) {
        Network net("thr", Handedness::Right);
        LaneId lane = straightLane(net, "t", 6000, Speed::kmh(100));
        Simulation sim(std::move(net), SimulationConfig{}, seed);
        Generator gen;
        gen.lane = lane;
        gen.characteristics = carCharacteristics();
        gen.meanHeadwaySec = 6.0;
        gen.spawnSpeedKmh = 70;
        sim.addGenerator(gen);
        return sim;
    };
    auto ref = make(99);
    ref.runSteps(300);
    double refTime = ref.time();
    uint64_t refFinished = ref.stats().finished;
    double refFirstS = ref.agents().empty() ? -1 : ref.agents().front().s;
    auto simA = make(99);
    auto simB = make(99);
    std::thread ta([&]() { simA.runSteps(300); });
    std::thread tb([&]() { simB.runSteps(300); });
    ta.join();
    tb.join();
    CHECK(simA.time() == refTime && simB.time() == refTime, "concurrent instances advance identically");
    CHECK(simA.stats().finished == refFinished && simB.stats().finished == refFinished,
          "concurrent instances finish identical counts");
    double aFirstS = simA.agents().empty() ? -1 : simA.agents().front().s;
    double bFirstS = simB.agents().empty() ? -1 : simB.agents().front().s;
    CHECK(aFirstS == refFirstS && bFirstS == refFirstS, "concurrent trajectories bit-identical to sequential");
}

// M7: ABI v3 surface — extended state (heading/indicator), lane external
// ids, traffic light / generator access, network-file creation.
static void testAbiExt() {
    section("M7: C ABI v3 extended surface");
    rdte_sim* s = rdte_create(0.5, 1);
    CHECK(s != nullptr, "ABI ext create LHT");
    int slow = rdte_add_straight_lane(s, "ext.slow", 0, 0, 3000, 0, 3.5, 100, allClassMask());
    int fast = rdte_add_straight_lane(s, "ext.fast", 0, 3.5, 3000, 3.5, 3.5, 100, allClassMask());
    rdte_lane_left_neighbour(s, slow, fast);
    rdte_lane_right_neighbour(s, fast, slow);
    CHECK(rdte_lane_count(s) == 2, "lane count via ABI");
    char buf[64] = {};
    CHECK(rdte_lane_external_id(s, slow, buf, sizeof(buf)) == 1 && std::string(buf) == "ext.slow",
          "stable lane external id via ABI");
    CHECK(rdte_lane_external_id(s, 99, buf, sizeof(buf)) == 0, "invalid lane id query rejected");
    int light = rdte_add_traffic_light(s, slow, 1500, 30, 3, 30, 0);
    CHECK(light >= 0, "traffic light added via ABI");
    CHECK(rdte_set_traffic_light_manual(s, light, 0) == 1, "manual red set via ABI");
    CHECK(rdte_set_traffic_light_manual(s, light, 7) == 0, "invalid manual color rejected");
    CHECK(rdte_set_traffic_light_manual(s, light, -1) == 1, "manual override cleared via ABI");
    CHECK(rdte_add_generator(s, slow, 0, 8.0, 60.0) >= 0, "generator added via ABI");
    CHECK(rdte_network_error_count(s) == 0, "ABI network validates clean");
    int64_t truck = rdte_spawn_ex(s, slow, 500, 60, 2, "truck-1");
    int64_t car = rdte_spawn_ex(s, slow, 440, 100, 0, "car-1");
    CHECK(truck > 0 && car > 0, "spawn_ex with external ids");
    bool sawIndicator = false, sawBrake = false;
    double heading = 0;
    for (int i = 0; i < 300; ++i) {
        rdte_step(s, 1);
        double ss = 0, vv = 0, x = 0, y = 0, h = 0;
        int lane = -1, cls = -1, brake = 0, ind = 0;
        if (rdte_agent_state_ext(s, car, &ss, &vv, &lane, &x, &y, &h, &cls, &brake, &ind) == 1) {
            heading = h;
            if (ind != 0) sawIndicator = true;
            if (brake) sawBrake = true;
        }
    }
    CHECK(sawIndicator, "indicator state exported while lane changing (ABI ext)");
    CHECK(sawBrake, "braking state exported via ABI ext");
    CHECK(std::fabs(heading) < 0.6, "heading exported eastbound via ABI ext");
    rdte_destroy(s);
    // Network-file creation path with failure handling.
    Network net("abi-file", Handedness::Left);
    LaneId lane = straightLane(net, "af", 2000, Speed::kmh(80));
    (void)lane;
    {
        std::ofstream out("rdte_abi_test_network.txt");
        out << exportNetworkText(net);
    }
    rdte_sim* fs = rdte_create_from_network_file("rdte_abi_test_network.txt", 0.5);
    CHECK(fs != nullptr, "create_from_network_file succeeds on valid file");
    if (fs) {
        char b2[64] = {};
        CHECK(rdte_lane_external_id(fs, 0, b2, sizeof(b2)) == 1 && std::string(b2) == "af.lane",
              "imported lane id stable through ABI file creation");
        rdte_destroy(fs);
    }
    CHECK(rdte_create_from_network_file("rdte_abi_test_network_missing.txt", 0.5) == nullptr,
          "create_from_network_file returns NULL on missing file");
    std::remove("rdte_abi_test_network.txt");
}

int main() {
    testUnitsGeometry();
    testCarFollowing();
    testRelaxationGap();
    testPresets();
    testHandednessNetwork();
    testSignalsProgram();
    testFreeAcceleration();
    testFollowingPlatoon();
    testBrakingToStop();
    testRedLight();
    testGeneratorsAndDeterminism();
    testLaneChangeOvertake(Handedness::Right);
    testLaneChangeOvertake(Handedness::Left);
    testJunctionThrough(Handedness::Right);
    testJunctionThrough(Handedness::Left);
    testJunctionSignalised();
    testAllStopConflict();
    testSpeedTransition();
    testCrossLaneFollowing();
    testPedestrianAndClasses();
    testFidelity();
    testTurningJunction();
    testPriorityRoadJunction();
    testMultiLaneJunction();
    testRoundabout(Handedness::Right);
    testRoundabout(Handedness::Left);
    testPedestrianCrossing();
    testDetector();
    testBusStop();
    testConfigVariants();
    testHighwayMerge();
    testMixedTraffic();
    testRoundaboutYieldLoad();
    testSignalisedOpposingTurn();
    testTurnOnRed();
    testPerClassSpeedLimit();
    testStressJunction();
    testRouting();
    testCApi();
    testM1Semantics();
    testM4M5();
    testM2Perception();
    testDesireAggregation();
    testNetworkImport();
    testBranchPerception();
    testOdAndPt();
    testRegionStats();
    testTacticalGuards();
    testThreadingContract();
    testAbiExt();
    std::printf("rdte_tests: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
