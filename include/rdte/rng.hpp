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
private:
    uint64_t state_ = 0;
};

} // namespace rdte
