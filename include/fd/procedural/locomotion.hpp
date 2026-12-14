#pragma once
// Procedural movement: a spring-driven root controller (natural acceleration/deceleration with
// a closed-form trajectory prediction for motion matching), plus pose modifiers that position
// the body from that motion: leaning into acceleration and orientation warping (lower body
// turns toward the travel direction while the upper body keeps facing the aim direction).

#include <span>
#include <vector>

#include "fd/skeleton/modifier.hpp"

namespace fd::proc {

struct LocomotionSettings {
  float velocity_halflife = 0.25f;  // how quickly speed follows the stick
  float facing_halflife = 0.15f;
};

class LocomotionController {
 public:
  LocomotionSettings settings;

  /// Steps the simulation. `desired_velocity` is world-space (Y ignored), `desired_yaw` radians
  /// about +Y (0 faces +Z).
  void update(Vec3 desired_velocity, float desired_yaw, float dt);
  /// Closed-form prediction of future root positions and yaws at `times` (seconds ahead),
  /// assuming the input stays constant. Matches what update() would produce.
  void predict(Vec3 desired_velocity, float desired_yaw, std::span<const float> times, std::span<Vec3> positions,
               std::span<float> yaws) const;

  void teleport(Vec3 position, float yaw);
  Transform root() const;  // world transform of the character root

  Vec3 position;
  Vec3 velocity;
  Vec3 acceleration;
  float yaw = 0.0f;
  float yaw_velocity = 0.0f;
};

/// Leans the trunk into horizontal acceleration (and slightly into turns), spread over a chain
/// of spine bones. The acceleration input is world-space, set each frame by the game.
class LeanModifier final : public PoseModifier {
 public:
  /// `bones` from the pelvis upward; `weights` (same size) sum to roughly 1.
  LeanModifier(std::vector<BoneIndex> bones, std::vector<float> weights);
  Vec3 acceleration;               // world space, metres / s^2
  float radians_per_accel = 0.035f;
  float max_lean = deg_to_rad(18.0f);
  float halflife = 0.12f;

  std::string_view name() const override { return "lean"; }
  void apply(PoseContext& ctx) override;
  Vec3 current_lean() const { return lean_; }  // world scaled-axis

 private:
  std::vector<BoneIndex> bones_;
  std::vector<float> weights_;
  Vec3 lean_, lean_vel_;
};

/// Rotates the pelvis by `angle` about +Y and counter-rotates the spine bones so the chest keeps
/// its orientation: legs follow the travel direction while the torso aims elsewhere (strafing).
class OrientationWarp final : public PoseModifier {
 public:
  OrientationWarp(BoneIndex pelvis, std::vector<BoneIndex> spine, std::vector<float> spine_weights);
  /// Signed yaw between facing and travel direction; clamped to +-max_angle.
  float angle = 0.0f;
  float max_angle = deg_to_rad(65.0f);
  float halflife = 0.1f;

  std::string_view name() const override { return "orientation_warp"; }
  void apply(PoseContext& ctx) override;
  float current_angle() const { return current_; }

  /// Helper: warp angle for a root facing `yaw` moving with `velocity` (0 when nearly still;
  /// backwards travel maps to a backwards-facing gait rather than a 180 degree twist).
  static float angle_for(float yaw, Vec3 velocity, float min_speed = 0.3f);

 private:
  BoneIndex pelvis_;
  std::vector<BoneIndex> spine_;
  std::vector<float> weights_;
  float current_ = 0.0f, vel_ = 0.0f;
};

}  // namespace fd::proc
