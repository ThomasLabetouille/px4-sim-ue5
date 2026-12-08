// Deterministic random numbers, identical on every platform.
// std::normal_distribution is implementation-defined (libstdc++ and MSVC give different sequences),
// so SimCore uses its own generator: xoshiro256** seeded by SplitMix64, Box-Muller for Gaussians.
#pragma once

#include <cmath>
#include <cstdint>

namespace simcore {

class Rng {
public:
    explicit Rng(uint64_t seed = 0) { reseed(seed); }

    void reseed(uint64_t seed) {
        uint64_t sm = seed;
        for (auto& w : s_) w = splitmix64(sm);
        hasSpare_ = false;
    }

    // Independent stream derived from a parent seed and a stream id (one per sensor, wind, ...).
    static Rng stream(uint64_t seed, uint64_t id) {
        uint64_t sm = seed ^ (0x9E3779B97F4A7C15ULL * (id + 1));
        return Rng(splitmix64(sm));
    }

    uint64_t next() {
        const uint64_t result = rotl(s_[1] * 5, 7) * 9;
        const uint64_t t = s_[1] << 17;
        s_[2] ^= s_[0]; s_[3] ^= s_[1]; s_[1] ^= s_[2]; s_[0] ^= s_[3];
        s_[2] ^= t;
        s_[3] = rotl(s_[3], 45);
        return result;
    }

    // Uniform in [0, 1) with 53 random bits.
    double uniform() { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }

    // Standard normal (Box-Muller, polar-free form; caches the second value).
    double gaussian() {
        if (hasSpare_) { hasSpare_ = false; return spare_; }
        double u1 = uniform();
        if (u1 < 1e-300) u1 = 1e-300;
        const double u2 = uniform();
        const double r = std::sqrt(-2.0 * std::log(u1));
        const double a = 2.0 * 3.14159265358979323846 * u2;
        spare_ = r * std::sin(a);
        hasSpare_ = true;
        return r * std::cos(a);
    }

private:
    static uint64_t rotl(uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
    static uint64_t splitmix64(uint64_t& x) {
        uint64_t z = (x += 0x9E3779B97F4A7C15ULL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }

    uint64_t s_[4]{};
    bool hasSpare_ = false;
    double spare_ = 0.0;
};

}  // namespace simcore
