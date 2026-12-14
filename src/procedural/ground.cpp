#include "fd/procedural/ground.hpp"

#include <algorithm>

namespace fd::proc {

std::optional<GroundHit> PlaneGround::raycast(Vec3 origin, Vec3 direction, float max_distance) const {
  const float denom = dot(direction, normal_);
  if (std::fabs(denom) < 1e-8f) return std::nullopt;
  const float t = dot(point_ - origin, normal_) / denom;
  if (t < 0.0f || t > max_distance) return std::nullopt;
  return GroundHit{origin + direction * t, normal_, t};
}

// ---------------------------------------------------------------------------------------------
HeightfieldGround::HeightfieldGround(float origin_x, float origin_z, float cell_size, int cells_x, int cells_z)
    : ox_(origin_x), oz_(origin_z), cell_(cell_size), nx_(std::max(cells_x, 1)), nz_(std::max(cells_z, 1)),
      heights_(static_cast<std::size_t>((nx_ + 1) * (nz_ + 1)), 0.0f) {}

float HeightfieldGround::sample(int ix, int iz) const {
  ix = std::clamp(ix, 0, nx_);
  iz = std::clamp(iz, 0, nz_);
  return heights_[static_cast<std::size_t>(iz * (nx_ + 1) + ix)];
}

float HeightfieldGround::height(float x, float z) const {
  const float fx = clamp((x - ox_) / cell_, 0.0f, static_cast<float>(nx_));
  const float fz = clamp((z - oz_) / cell_, 0.0f, static_cast<float>(nz_));
  const int ix = std::min(static_cast<int>(fx), nx_ - 1), iz = std::min(static_cast<int>(fz), nz_ - 1);
  const float tx = fx - static_cast<float>(ix), tz = fz - static_cast<float>(iz);
  const float h00 = sample(ix, iz), h10 = sample(ix + 1, iz), h01 = sample(ix, iz + 1), h11 = sample(ix + 1, iz + 1);
  return lerp(lerp(h00, h10, tx), lerp(h01, h11, tx), tz);
}

Vec3 HeightfieldGround::normal(float x, float z) const {
  const float e = cell_;
  const float dx = height(x - e, z) - height(x + e, z);
  const float dz = height(x, z - e) - height(x, z + e);
  return normalize(Vec3{dx, 2.0f * e, dz});
}

std::optional<GroundHit> HeightfieldGround::raycast(Vec3 origin, Vec3 direction, float max_distance) const {
  auto f = [&](float t) {
    const Vec3 p = origin + direction * t;
    return p.y - height(p.x, p.z);
  };
  if (std::fabs(direction.x) < 1e-6f && std::fabs(direction.z) < 1e-6f) {
    if (std::fabs(direction.y) < 1e-6f) return std::nullopt;
    const float h = height(origin.x, origin.z);
    const float t = (origin.y - h) / -direction.y;
    if (t < 0.0f || t > max_distance) return std::nullopt;
    return GroundHit{{origin.x, h, origin.z}, normal(origin.x, origin.z), t};
  }
  if (f(0.0f) <= 0.0f) return GroundHit{origin, normal(origin.x, origin.z), 0.0f};
  const float step = cell_ * 0.5f;
  float t0 = 0.0f;
  for (float t1 = step;; t1 += step) {
    t1 = std::min(t1, max_distance);
    if (f(t1) <= 0.0f) {
      float lo = t0, hi = t1;
      for (int i = 0; i < 24; ++i) {
        const float mid = 0.5f * (lo + hi);
        (f(mid) > 0.0f ? lo : hi) = mid;
      }
      const Vec3 p = origin + direction * hi;
      return GroundHit{p, normal(p.x, p.z), hi};
    }
    if (t1 >= max_distance) break;
    t0 = t1;
  }
  return std::nullopt;
}

HeightfieldGround HeightfieldGround::stairs(float step_height, float step_depth, int steps) {
  HeightfieldGround g(-4.0f, -4.0f, 0.02f, 400, 600);
  for (int iz = 0; iz <= g.nz_; ++iz) {
    const float z = g.oz_ + static_cast<float>(iz) * g.cell_;
    const int k = z < 0.0f ? 0 : std::min(steps, static_cast<int>(z / step_depth) + 1);
    for (int ix = 0; ix <= g.nx_; ++ix) g.at(ix, iz) = static_cast<float>(k) * step_height;
  }
  return g;
}

HeightfieldGround HeightfieldGround::slope(float angle_radians) {
  HeightfieldGround g(-4.0f, -4.0f, 0.05f, 160, 240);
  const float k = std::tan(angle_radians);
  for (int iz = 0; iz <= g.nz_; ++iz) {
    const float z = g.oz_ + static_cast<float>(iz) * g.cell_;
    for (int ix = 0; ix <= g.nx_; ++ix) g.at(ix, iz) = z > 0.0f ? k * z : 0.0f;
  }
  return g;
}

HeightfieldGround HeightfieldGround::bumps(float amplitude, float wavelength, unsigned seed) {
  HeightfieldGround g(-6.0f, -6.0f, 0.05f, 240, 240);
  float phase[4];
  unsigned s = seed * 2654435761u + 1u;
  for (float& p : phase) {
    s = s * 1664525u + 1013904223u;
    p = static_cast<float>(s >> 8) / static_cast<float>(1u << 24) * kTwoPi;
  }
  const float k = kTwoPi / wavelength;
  for (int iz = 0; iz <= g.nz_; ++iz) {
    for (int ix = 0; ix <= g.nx_; ++ix) {
      const float x = g.ox_ + static_cast<float>(ix) * g.cell_, z = g.oz_ + static_cast<float>(iz) * g.cell_;
      g.at(ix, iz) = amplitude * 0.5f *
                     (std::sin(k * x + phase[0]) * std::cos(k * 0.7f * z + phase[1]) +
                      0.5f * std::sin(k * 1.9f * (x + z) + phase[2]) + 0.3f * std::cos(k * 2.3f * z + phase[3]));
    }
  }
  return g;
}

}  // namespace fd::proc
