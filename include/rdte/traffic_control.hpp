#pragma once
#include "network.hpp"
#include <optional>
#include <string>
#include <vector>

namespace rdte {

enum class TrafficLightColor { Red, Yellow, Green, PreGreen, Black };
inline bool isRedOrYellow(TrafficLightColor c) { return c == TrafficLightColor::Red || c == TrafficLightColor::Yellow; }

struct SignalPhase {
    TrafficLightColor color = TrafficLightColor::Red;
    double duration = 10.0; // seconds
};

// A signal program is a pure function of time since program start, which makes
// signal behaviour deterministic and independent of step scheduling.
struct SignalProgram {
    std::vector<SignalPhase> phases;
    double offset = 0.0; // seconds added to time before evaluating cycle
    [[nodiscard]] double cycleDuration() const {
        double d = 0;
        for (auto& p : phases) d += p.duration;
        return d;
    }
    [[nodiscard]] TrafficLightColor colorAt(double timeSinceStart) const {
        if (phases.empty()) return TrafficLightColor::Black;
        double cycle = cycleDuration();
        if (cycle <= 0) return phases.front().color;
        double t = std::fmod(timeSinceStart + offset, cycle);
        if (t < 0) t += cycle;
        for (auto& p : phases) {
            if (t < p.duration) return p.color;
            t -= p.duration;
        }
        return phases.back().color;
    }
};

struct TrafficLight {
    std::string id;
    LaneId lane = kNoLane;
    double s = 0.0; // longitudinal position of stop line on lane
    SignalProgram program;
    double programStartTime = 0.0;
    // Manual override (when set, program is ignored). Used by tests / external control.
    std::optional<TrafficLightColor> manualColor;
    bool allowTurnOnRed = false;

    [[nodiscard]] TrafficLightColor colorAt(double simTime) const {
        if (manualColor) return *manualColor;
        return program.colorAt(simTime - programStartTime);
    }
};

// Standard two-phase crossroads program for a group: green, yellow, red,
// (all-red gap handled by phase durations of the other group).
inline SignalProgram twoPhaseProgram(double green, double yellow, double red, double offset) {
    SignalProgram p;
    p.phases = {{TrafficLightColor::Green, green}, {TrafficLightColor::Yellow, yellow}, {TrafficLightColor::Red, red}};
    p.offset = offset;
    return p;
}

} // namespace rdte
