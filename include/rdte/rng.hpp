#pragma once
#include <cstdint>
#include <cmath>

namespace rdte {

// Deterministic RNG: splitmix64 generator. Independent streams are created by
// seeding with (masterSeed, streamId) so one stream's consumption never perturbs
// another — a prerequisite for reproducible, order-independent simulation.
class Rng {
public:
    Rng() = default;
    Rng(uint64_t seed, uint64_t streamId = 0) { reseed(seed, streamId); }
    void reseed(uint64_t seed, uint64_t streamId = 0) {
        state_ = seed + 0x9E3779B97F4A7C15ULL * (streamId + 1);
        hasSpare_ = false;
        spare_ = 0.0;
        nextU64();
    }
    uint64_t nextU64() {
        uint64_t z = (state_ += 0x9E3779B97F4A7C15ULL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    // Uniform in [0,1)
    double nextDouble() { return static_cast<double>(nextU64() >> 11) * (1.0 / 9007199254740992.0); }
    double uniform(double lo, double hi) { return lo + (hi - lo) * nextDouble(); }
    // Exponential with given mean (>0).
    double exponential(double mean) {
        double u = nextDouble();
        if (u <= 0.0) u = 1e-300;
        return -std::log(1.0 - u) * mean;
    }
    int nextInt(int n) { return n <= 0 ? 0 : static_cast<int>(nextU64() % static_cast<uint64_t>(n)); }

    // Standard normal via Box-Muller (cached spare keeps streams deterministic
    // and independent of call order across generators using own streams).
    double standardNormal() {
        if (hasSpare_) { hasSpare_ = false; return spare_; }
        double u1 = std::max(1e-300, nextDouble());
        double u2 = nextDouble();
        double r = std::sqrt(-2.0 * std::log(u1));
        double theta = 2.0 * 3.14159265358979323846 * u2;
        spare_ = r * std::sin(theta);
        hasSpare_ = true;
        return r * std::cos(theta);
    }
    double normal(double mean, double stdDev) { return mean + stdDev * standardNormal(); }
    // Rejection-sampled truncated normal on [lo, hi]; falls back to clamping
    // after a bounded number of tries so the stream always terminates.
    double truncatedNormal(double mean, double stdDev, double lo, double hi) {
        if (!(stdDev > 0) || !(hi > lo)) return mean < lo ? lo : (mean > hi ? hi : mean);
        for (int i = 0; i < 100; ++i) {
            double v = normal(mean, stdDev);
            if (v >= lo && v <= hi) return v;
        }
        double v = normal(mean, stdDev);
        return v < lo ? lo : (v > hi ? hi : v);
    }
    double logNormal(double mu, double sigma) { return std::exp(mu + sigma * standardNormal()); }
    // Triangular on [lo, hi] with mode in [lo, hi] (inverse-CDF sampling).
    double triangular(double lo, double mode, double hi) {
        if (!(hi > lo)) return lo;
        double m = mode < lo ? lo : (mode > hi ? hi : mode);
        double u = nextDouble();
        double c = (m - lo) / (hi - lo);
        if (u < c) return lo + std::sqrt(u * (hi - lo) * (m - lo));
        return hi - std::sqrt((1.0 - u) * (hi - lo) * (hi - m));
    }
    // Index drawn proportionally to non-negative weights; -1 if total <= 0.
    template <typename Weights>
    int discreteWeighted(const Weights& weights) {
        double total = 0.0;
        for (double w : weights) if (w > 0) total += w;
        if (!(total > 0)) return -1;
        double r = nextDouble() * total;
        double acc = 0.0;
        int idx = -1;
        for (std::size_t i = 0; i < weights.size(); ++i) {
            if (weights[i] > 0) acc += weights[i];
            if (idx < 0 && r < acc) idx = static_cast<int>(i);
        }
        return idx < 0 ? static_cast<int>(weights.size()) - 1 : idx;
    }
private:
    uint64_t state_ = 0;
    double spare_ = 0.0;
    bool hasSpare_ = false;
};

} // namespace rdte
