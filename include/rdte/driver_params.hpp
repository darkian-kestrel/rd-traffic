#pragma once
#include "units.hpp"
#include <cstdint>
#include <string>
#include <optional>

namespace rdte {

// Driver / behaviour parameters. Defaults are OTS ParameterTypes /
// AbstractIdm / LmrsParameters defaults (BSD-licensed reference, see
// docs/REFERENCE.md). A parameter object is per-agent (value semantics),
// which replaces OTS's claimed/overridden global Parameters bag: relaxation
// writes currentT/currentKappa on the agent instead of mutating shared state.
struct DriverParams {
    Acceleration a{1.25};        // max desired acceleration [m/s^2]
    Acceleration b{2.09};        // comfortable deceleration (positive magnitude)
    Acceleration bCrit{3.5};     // critical deceleration, e.g. stop/go at lights
    Acceleration b0{0.5};        // adjustment deceleration cap on free term
    Length s0{3.0};              // standstill gap
    Duration T{1.2};             // desired headway time (base)
    Duration Tmin{0.56};
    Duration Tmax{1.2};
    Duration tau{25.0};          // headway relaxation time
    Duration dt{0.5};            // nominal model step (informational; sim dt rules)
    double delta = 4.0;          // IDM free-term exponent
    double kappa = 0.0;          // speed-difference relaxation sensitivity (current value lives on agent)
    double fSpeed = 1.0;         // lane speed-limit adherence factor
    double fSpeedGtu = 1.0;      // vehicle-type speed-limit adherence factor
    Speed vCong{60.0 / 3.6};     // congestion speed threshold (OTS default)
    Duration lcDur{3.0};         // regular lane-change duration
    Duration t0{43.0};           // look-ahead time for mandatory lane changes
    Length lookahead{295.0};     // perception look-ahead distance
    Length lookback{200.0};      // perception look-back distance
    // LMRS lane-change thresholds
    double dFree = 0.365;
    double dSync = 0.577;
    double dCoop = 0.788;
    double lambdaV = 1.0; // OTS LAMBDA_V: weight of voluntary desire in aggregation (LmrsUtil)
    Speed vGain{69.6 / 3.6};     // anticipation speed difference at full desire
    double socio = 1.0;          // sensitivity to others' speed (reserved, used in speed incentive weighting)

    [[nodiscard]] std::optional<std::string> validate() const {
        auto bad = [](const char* m) { return std::optional<std::string>{m}; };
        if (!(a.si() > 0)) return bad("a must be positive");
        if (!(b.si() > 0)) return bad("b must be positive");
        if (!(b0.si() > 0 && b0.si() < b.si()) ) return bad("need 0 < b0 < b");
        if (!(b.si() < bCrit.si())) return bad("need b < bCrit");
        if (!(s0.si() > 0)) return bad("s0 must be positive");
        if (!(T.si() >= 0)) return bad("T must be >= 0");
        if (!(Tmin.si() > 0 && Tmin.si() < Tmax.si())) return bad("need 0 < Tmin < Tmax");
        if (!(tau.si() > 0)) return bad("tau must be positive");
        if (!(delta > 0)) return bad("delta must be positive");
        if (!(kappa >= 0 && kappa <= 1)) return bad("kappa must be in [0,1]");
        if (!(fSpeed > 0 && fSpeedGtu > 0)) return bad("speed factors must be positive");
        if (!(lcDur.si() > 0)) return bad("lcDur must be positive");
        if (!(dFree >= 0 && dFree < dSync && dSync < dCoop && dCoop <= 1)) return bad("need 0<=dFree<dSync<dCoop<=1");
        return std::nullopt;
    }
};

enum class GtuClass : int {
    Car = 0,
    Bus = 1,        // includes kombi / minibus presets
    Truck = 2,
    Motorcycle = 3,
    Bicycle = 4,
    Pedestrian = 5,
    Van = 6,
    Emergency = 7,
    Moped = 8,
};
inline constexpr uint32_t classMask(GtuClass c) { return 1u << static_cast<int>(c); }
inline constexpr uint32_t allClassMask() { return (1u << 9) - 1u; }
inline const char* gtuClassName(GtuClass c) {
    switch (c) {
        case GtuClass::Car: return "Car";
        case GtuClass::Bus: return "Bus";
        case GtuClass::Truck: return "Truck";
        case GtuClass::Motorcycle: return "Motorcycle";
        case GtuClass::Bicycle: return "Bicycle";
        case GtuClass::Pedestrian: return "Pedestrian";
        case GtuClass::Van: return "Van";
        case GtuClass::Emergency: return "Emergency";
        case GtuClass::Moped: return "Moped";
    }
    return "?";
}
inline bool isMotorVehicle(GtuClass c) {
    return c == GtuClass::Car || c == GtuClass::Bus || c == GtuClass::Truck || c == GtuClass::Motorcycle ||
           c == GtuClass::Van || c == GtuClass::Emergency || c == GtuClass::Moped;
}

struct VehicleCharacteristics {
    GtuClass cls = GtuClass::Car;
    Length length{4.19};
    Length width{1.7};
    Speed maxSpeed{180.0 / 3.6};
    std::optional<Speed> typeSpeedLimit; // e.g. legal limit for GTU type
    Acceleration maxAcceleration{2.5};   // vehicle capability bound (VehicleModel.MINMAX in OTS)
    Acceleration minAcceleration{-6.0};  // most negative acceleration vehicle can produce
    // How many lanes away from the slow (handedness) side this class may go.
    // -1 = unlimited. Trucks/buses: 1 (slow lane + one passing lane).
    // Bicycles/pedestrians: 0 (stay on slow-side lane).
    int maxLanesFromSlowSide = -1;
    bool mayChangeLane = true;
    DriverParams params{};

    [[nodiscard]] std::optional<std::string> validate() const {
        if (!(length.si() > 0)) return std::string{"length must be positive"};
        if (!(width.si() > 0)) return std::string{"width must be positive"};
        if (!(maxSpeed.si() > 0)) return std::string{"maxSpeed must be positive"};
        if (!(maxAcceleration.si() > 0)) return std::string{"maxAcceleration must be positive"};
        if (!(minAcceleration.si() < 0)) return std::string{"minAcceleration must be negative"};
        if (auto e = params.validate()) return e;
        return std::nullopt;
    }
};

// Presets. Dimensions/max speeds follow OTS DefaultsNl where available
// (car 4.19x1.7 @180km/h, truck 12x2.55 @~90km/h, bus 12x2.55 @100km/h,
// motorcycle 2.1x0.7 @180km/h, bicycle 1.9x0.6 @35km/h). Behavioural
// capability bounds (acceleration) are RDTE presets, documented in docs/MODELS.md.
inline VehicleCharacteristics carCharacteristics() {
    VehicleCharacteristics c;
    c.cls = GtuClass::Car; c.length = Length{4.19}; c.width = Length{1.7};
    c.maxSpeed = Speed::kmh(180); c.maxAcceleration = Acceleration{2.5}; c.minAcceleration = Acceleration{-6.0};
    c.maxLanesFromSlowSide = -1; c.mayChangeLane = true;
    return c;
}
inline VehicleCharacteristics kombiCharacteristics() {
    // Zimbabwean minibus taxi: shorter/lighter than a full bus, brisk acceleration.
    VehicleCharacteristics c;
    c.cls = GtuClass::Bus; c.length = Length{5.8}; c.width = Length{2.0};
    c.maxSpeed = Speed::kmh(140); c.maxAcceleration = Acceleration{1.8}; c.minAcceleration = Acceleration{-5.0};
    c.maxLanesFromSlowSide = 1; c.mayChangeLane = true;
    c.params.a = Acceleration{1.0};
    return c;
}
inline VehicleCharacteristics busCharacteristics() {
    VehicleCharacteristics c;
    c.cls = GtuClass::Bus; c.length = Length{12.0}; c.width = Length{2.55};
    c.maxSpeed = Speed::kmh(100); c.maxAcceleration = Acceleration{0.9}; c.minAcceleration = Acceleration{-4.0};
    c.maxLanesFromSlowSide = 1; c.mayChangeLane = true;
    c.params.a = Acceleration{0.8}; c.params.b = Acceleration{1.8}; c.params.bCrit = Acceleration{3.0};
    c.params.Tmax = Duration{1.6}; c.params.T = Duration{1.6};
    return c;
}
inline VehicleCharacteristics truckCharacteristics() {
    VehicleCharacteristics c;
    c.cls = GtuClass::Truck; c.length = Length{12.0}; c.width = Length{2.55};
    c.maxSpeed = Speed::kmh(90); c.typeSpeedLimit = Speed::kmh(90);
    c.maxAcceleration = Acceleration{0.7}; c.minAcceleration = Acceleration{-4.0};
    c.maxLanesFromSlowSide = 1; c.mayChangeLane = true;
    c.params.a = Acceleration{0.7}; c.params.b = Acceleration{1.8}; c.params.bCrit = Acceleration{3.0};
    c.params.Tmax = Duration{1.6}; c.params.T = Duration{1.6};
    return c;
}
inline VehicleCharacteristics motorcycleCharacteristics() {
    VehicleCharacteristics c;
    c.cls = GtuClass::Motorcycle; c.length = Length{2.1}; c.width = Length{0.7};
    c.maxSpeed = Speed::kmh(180); c.maxAcceleration = Acceleration{3.5}; c.minAcceleration = Acceleration{-7.0};
    c.maxLanesFromSlowSide = -1; c.mayChangeLane = true;
    c.params.a = Acceleration{2.0}; c.params.s0 = Length{2.0};
    return c;
}
inline VehicleCharacteristics bicycleCharacteristics() {
    VehicleCharacteristics c;
    c.cls = GtuClass::Bicycle; c.length = Length{1.9}; c.width = Length{0.6};
    c.maxSpeed = Speed::kmh(35); c.maxAcceleration = Acceleration{1.0}; c.minAcceleration = Acceleration{-3.0};
    c.maxLanesFromSlowSide = 0; c.mayChangeLane = false;
    c.params.a = Acceleration{0.8}; c.params.b = Acceleration{1.5}; c.params.bCrit = Acceleration{2.5};
    c.params.b0 = Acceleration{0.4}; c.params.s0 = Length{1.5}; c.params.Tmax = Duration{1.0}; c.params.T = Duration{1.0};
    c.params.fSpeed = 1.0;
    return c;
}
inline VehicleCharacteristics pedestrianCharacteristics() {
    VehicleCharacteristics c;
    c.cls = GtuClass::Pedestrian; c.length = Length{0.5}; c.width = Length{0.5};
    c.maxSpeed = Speed::kmh(6.0); c.maxAcceleration = Acceleration{1.0}; c.minAcceleration = Acceleration{-2.0};
    c.maxLanesFromSlowSide = 0; c.mayChangeLane = false;
    c.params.a = Acceleration{0.8}; c.params.b = Acceleration{1.5}; c.params.bCrit = Acceleration{2.5};
    c.params.b0 = Acceleration{0.5}; c.params.s0 = Length{0.5}; c.params.Tmax = Duration{0.8}; c.params.T = Duration{0.8};
    c.params.delta = 4.0;
    return c;
}
inline VehicleCharacteristics vanCharacteristics() {
    // OTS DefaultsNl VAN template dims (5.0 x 2.4 @180 km/h); capability bounds
    // and lane restriction are RDTE presets (van treated like a car/bus hybrid).
    VehicleCharacteristics c;
    c.cls = GtuClass::Van; c.length = Length{5.0}; c.width = Length{2.4};
    c.maxSpeed = Speed::kmh(180); c.maxAcceleration = Acceleration{2.0}; c.minAcceleration = Acceleration{-5.5};
    c.maxLanesFromSlowSide = 1; c.mayChangeLane = true;
    c.params.a = Acceleration{1.1}; c.params.Tmax = Duration{1.4}; c.params.T = Duration{1.4};
    return c;
}
inline VehicleCharacteristics emergencyCharacteristics() {
    // OTS DefaultsNl EMERGENCY_VEHICLE template dims (5.0 x 2.55 @180 km/h);
    // brisker defaults and soft-limit overspeed are RDTE presets.
    VehicleCharacteristics c;
    c.cls = GtuClass::Emergency; c.length = Length{5.0}; c.width = Length{2.55};
    c.maxSpeed = Speed::kmh(180); c.maxAcceleration = Acceleration{3.0}; c.minAcceleration = Acceleration{-7.0};
    c.maxLanesFromSlowSide = -1; c.mayChangeLane = true;
    c.params.a = Acceleration{1.8}; c.params.b = Acceleration{2.5}; c.params.bCrit = Acceleration{5.0};
    c.params.fSpeed = 1.2; c.params.fSpeedGtu = 1.2;
    c.params.Tmax = Duration{1.0}; c.params.T = Duration{1.0};
    return c;
}
inline VehicleCharacteristics mopedCharacteristics() {
    // OTS DefaultsNl MOPED inherits the BICYCLE template (1.9 x 0.6 @35 km/h);
    // motorised acceleration capability is an RDTE preset.
    VehicleCharacteristics c;
    c.cls = GtuClass::Moped; c.length = Length{1.9}; c.width = Length{0.6};
    c.maxSpeed = Speed::kmh(35); c.maxAcceleration = Acceleration{1.5}; c.minAcceleration = Acceleration{-3.5};
    c.maxLanesFromSlowSide = 0; c.mayChangeLane = false;
    c.params.a = Acceleration{1.2}; c.params.b = Acceleration{1.8}; c.params.bCrit = Acceleration{2.8};
    c.params.b0 = Acceleration{0.4}; c.params.s0 = Length{1.5}; c.params.Tmax = Duration{1.0}; c.params.T = Duration{1.0};
    return c;
}
inline VehicleCharacteristics presetCharacteristics(GtuClass cls) {
    switch (cls) {
        case GtuClass::Car: return carCharacteristics();
        case GtuClass::Bus: return busCharacteristics();
        case GtuClass::Truck: return truckCharacteristics();
        case GtuClass::Motorcycle: return motorcycleCharacteristics();
        case GtuClass::Bicycle: return bicycleCharacteristics();
        case GtuClass::Pedestrian: return pedestrianCharacteristics();
        case GtuClass::Van: return vanCharacteristics();
        case GtuClass::Emergency: return emergencyCharacteristics();
        case GtuClass::Moped: return mopedCharacteristics();
    }
    return carCharacteristics();
}

} // namespace rdte
