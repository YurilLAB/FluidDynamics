#pragma once
// Critically damped springs with exact (closed-form) integration: stable for any time step,
// frame-rate independent, and deterministic. Parameterised by half-life (seconds for the
// distance to the goal to halve), which is easier to tune than stiffness and damping.
// Formulation follows the well-known closed-form solution popularised for games (see
// docs/research/README.md, "springs").

#include "fd/core/math.hpp"

namespace fd::proc {

inline float halflife_to_damping(float halflife) { return (4.0f * 0.69314718056f) / (halflife + 1e-5f); }

inline void spring_damper(float& x, float& v, float goal, float halflife, float dt) {
  const float y = halflife_to_damping(halflife) * 0.5f;
  const float j0 = x - goal;
  const float j1 = v + j0 * y;
  const float eydt = std::exp(-y * dt);
  x = eydt * (j0 + j1 * dt) + goal;
  v = eydt * (v - j1 * y * dt);
}

inline void spring_damper(Vec3& x, Vec3& v, Vec3 goal, float halflife, float dt) {
  const float y = halflife_to_damping(halflife) * 0.5f;
  const Vec3 j0 = x - goal;
  const Vec3 j1 = v + j0 * y;
  const float eydt = std::exp(-y * dt);
  x = (j0 + j1 * dt) * eydt + goal;
  v = (v - j1 * (y * dt)) * eydt;
}

/// Rotation spring; `w` is angular velocity (scaled-axis per second).
inline void spring_damper(Quat& q, Vec3& w, Quat goal, float halflife, float dt) {
  const float y = halflife_to_damping(halflife) * 0.5f;
  const Vec3 j0 = to_scaled_axis(q * conjugate(goal));
  const Vec3 j1 = w + j0 * y;
  const float eydt = std::exp(-y * dt);
  q = normalize(from_scaled_axis((j0 + j1 * dt) * eydt) * goal);
  w = (w - j1 * (y * dt)) * eydt;
}

/// Character velocity spring: velocity eases to `desired_velocity` and position integrates the
/// eased velocity exactly. `acc` is carried between calls.
inline void velocity_spring(Vec3& pos, Vec3& vel, Vec3& acc, Vec3 desired_velocity, float halflife, float dt) {
  const float y = halflife_to_damping(halflife) * 0.5f;
  const Vec3 j0 = vel - desired_velocity;
  const Vec3 j1 = acc + j0 * y;
  const float eydt = std::exp(-y * dt);
  pos = (((-j1) / (y * y)) + ((-j0 - j1 * dt) / y)) * eydt + (j1 / (y * y)) + (j0 / y) + desired_velocity * dt + pos;
  vel = (j0 + j1 * dt) * eydt + desired_velocity;
  acc = (acc - j1 * (y * dt)) * eydt;
}

}  // namespace fd::proc
