#pragma once
// Strong-ish SI unit value types. The core works in SI internally
// (metre, m/s, m/s^2, second) exactly as DJUNITS values do in OTS
// (``.si``); wrappers exist so a length cannot silently be passed
// where a duration is expected at API boundaries.
#include <cmath>

namespace rdte {

struct Length {
    double value = 0.0; // metre
    constexpr Length() = default;
    explicit constexpr Length(double v) : value(v) {}
    [[nodiscard]] constexpr double si() const { return value; }
    [[nodiscard]] constexpr Length operator+(Length o) const { return Length{value + o.value}; }
    [[nodiscard]] constexpr Length operator-(Length o) const { return Length{value - o.value}; }
    [[nodiscard]] constexpr Length operator*(double k) const { return Length{value * k}; }
    [[nodiscard]] constexpr Length operator/(double k) const { return Length{value / k}; }
    constexpr Length& operator+=(Length o) { value += o.value; return *this; }
    constexpr Length& operator-=(Length o) { value -= o.value; return *this; }
    [[nodiscard]] constexpr bool operator<(Length o) const { return value < o.value; }
    [[nodiscard]] constexpr bool operator<=(Length o) const { return value <= o.value; }
    [[nodiscard]] constexpr bool operator>(Length o) const { return value > o.value; }
    [[nodiscard]] constexpr bool operator>=(Length o) const { return value >= o.value; }
    [[nodiscard]] constexpr bool operator==(Length o) const { return value == o.value; }
};
inline constexpr Length operator*(double k, Length v) { return v * k; }

struct Speed {
    double value = 0.0; // m/s
    constexpr Speed() = default;
    explicit constexpr Speed(double v) : value(v) {}
    [[nodiscard]] constexpr double si() const { return value; }
    [[nodiscard]] static constexpr Speed kmh(double v) { return Speed{v / 3.6}; }
    [[nodiscard]] constexpr double kmh() const { return value * 3.6; }
    [[nodiscard]] constexpr Speed operator+(Speed o) const { return Speed{value + o.value}; }
    [[nodiscard]] constexpr Speed operator-(Speed o) const { return Speed{value - o.value}; }
    [[nodiscard]] constexpr Speed operator*(double k) const { return Speed{value * k}; }
    [[nodiscard]] constexpr Speed operator/(double k) const { return Speed{value / k}; }
    constexpr Speed& operator+=(Speed o) { value += o.value; return *this; }
    constexpr Speed& operator-=(Speed o) { value -= o.value; return *this; }
    [[nodiscard]] constexpr bool operator<(Speed o) const { return value < o.value; }
    [[nodiscard]] constexpr bool operator<=(Speed o) const { return value <= o.value; }
    [[nodiscard]] constexpr bool operator>(Speed o) const { return value > o.value; }
    [[nodiscard]] constexpr bool operator>=(Speed o) const { return value >= o.value; }
    [[nodiscard]] constexpr bool operator==(Speed o) const { return value == o.value; }
    [[nodiscard]] constexpr Speed abs() const { return Speed{std::fabs(value)}; }
};
inline constexpr Speed operator*(double k, Speed v) { return v * k; }
inline Speed minSpeed(Speed a, Speed b) { return a < b ? a : b; }
inline Speed maxSpeed(Speed a, Speed b) { return a > b ? a : b; }

struct Acceleration {
    double value = 0.0; // m/s^2
    constexpr Acceleration() = default;
    explicit constexpr Acceleration(double v) : value(v) {}
    [[nodiscard]] constexpr double si() const { return value; }
    [[nodiscard]] constexpr Acceleration operator+(Acceleration o) const { return Acceleration{value + o.value}; }
    [[nodiscard]] constexpr Acceleration operator-(Acceleration o) const { return Acceleration{value - o.value}; }
    [[nodiscard]] constexpr Acceleration operator*(double k) const { return Acceleration{value * k}; }
    [[nodiscard]] constexpr Acceleration operator/(double k) const { return Acceleration{value / k}; }
    constexpr Acceleration& operator+=(Acceleration o) { value += o.value; return *this; }
    constexpr Acceleration& operator-=(Acceleration o) { value -= o.value; return *this; }
    [[nodiscard]] constexpr bool operator<(Acceleration o) const { return value < o.value; }
    [[nodiscard]] constexpr bool operator<=(Acceleration o) const { return value <= o.value; }
    [[nodiscard]] constexpr bool operator>(Acceleration o) const { return value > o.value; }
    [[nodiscard]] constexpr bool operator>=(Acceleration o) const { return value >= o.value; }
    [[nodiscard]] constexpr bool operator==(Acceleration o) const { return value == o.value; }
};
inline constexpr Acceleration operator*(double k, Acceleration v) { return v * k; }

struct Duration {
    double value = 0.0; // second
    constexpr Duration() = default;
    explicit constexpr Duration(double v) : value(v) {}
    [[nodiscard]] constexpr double si() const { return value; }
    [[nodiscard]] constexpr Duration operator+(Duration o) const { return Duration{value + o.value}; }
    [[nodiscard]] constexpr Duration operator-(Duration o) const { return Duration{value - o.value}; }
    [[nodiscard]] constexpr Duration operator*(double k) const { return Duration{value * k}; }
    [[nodiscard]] constexpr Duration operator/(double k) const { return Duration{value / k}; }
    [[nodiscard]] constexpr bool operator<(Duration o) const { return value < o.value; }
    [[nodiscard]] constexpr bool operator<=(Duration o) const { return value <= o.value; }
    [[nodiscard]] constexpr bool operator>(Duration o) const { return value > o.value; }
    [[nodiscard]] constexpr bool operator>=(Duration o) const { return value >= o.value; }
    [[nodiscard]] constexpr bool operator==(Duration o) const { return value == o.value; }
};
inline constexpr Duration operator*(double k, Duration v) { return v * k; }

struct Angle {
    double value = 0.0; // radian, CCW from +x, normalised to (-pi, pi]
    constexpr Angle() = default;
    explicit constexpr Angle(double v) : value(v) {}
    [[nodiscard]] constexpr double si() const { return value; }
};
inline Angle normalizedAngle(double a) {
    constexpr double pi = 3.14159265358979323846;
    while (a > pi) a -= 2.0 * pi;
    while (a <= -pi) a += 2.0 * pi;
    return Angle{a};
}
// Signed smallest rotation from b to a, in (-pi, pi] (mirrors OTS DefaultConflictRule diff loop).
inline double angleDifference(double a, double b) { return normalizedAngle(a - b).si(); }

} // namespace rdte
