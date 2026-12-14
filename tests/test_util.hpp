#pragma once
// Deterministic random numbers for tests. std:: distributions are not guaranteed to produce the
// same sequence across standard libraries, so this uses its own xorshift generator.

#include <cstdint>

#include "fd/core/math.hpp"

namespace fdtest {

class Rng {
 public:
  explicit Rng(std::uint64_t seed = 0x9E3779B97F4A7C15ull) : s_(seed ? seed : 1) {}
  std::uint64_t next() {
    s_ ^= s_ << 13;
    s_ ^= s_ >> 7;
    s_ ^= s_ << 17;
    return s_;
  }
  float uniform(float lo = 0.0f, float hi = 1.0f) {
    const float u = static_cast<float>(next() >> 40) / static_cast<float>(1ull << 24);
    return lo + (hi - lo) * u;
  }
  fd::Vec3 vec(float lo, float hi) { return {uniform(lo, hi), uniform(lo, hi), uniform(lo, hi)}; }
  fd::Vec3 unit_vector() {
    for (;;) {
      const fd::Vec3 v = vec(-1.0f, 1.0f);
      const float l = fd::length_sq(v);
      if (l > 0.01f && l <= 1.0f) return v / std::sqrt(l);
    }
  }
  fd::Quat rotation() { return fd::from_axis_angle(unit_vector(), uniform(-fd::kPi, fd::kPi)); }

 private:
  std::uint64_t s_;
};

}  // namespace fdtest
