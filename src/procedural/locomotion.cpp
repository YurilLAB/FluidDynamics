#include "fd/procedural/locomotion.hpp"

#include "fd/procedural/spring.hpp"

namespace fd::proc {

namespace {
Vec3 horizontal(Vec3 v) { return {v.x, 0.0f, v.z}; }

// Rotates bone b about a model-space axis by a scaled-axis rotation and refreshes its subtree.
void rotate_bone_model(PoseContext& ctx, BoneIndex b, Vec3 scaled_axis_model) {
  if (length_sq(scaled_axis_model) < 1e-14f) return;
  const auto i = static_cast<std::size_t>(b);
  set_model_rotation(*ctx.skeleton, b, normalize(from_scaled_axis(scaled_axis_model) * ctx.model[i].rotation), ctx.local,
                     ctx.model);
  ctx.refresh_model(b);
}
}  // namespace

void LocomotionController::update(Vec3 desired_velocity, float desired_yaw, float dt) {
  velocity_spring(position, velocity, acceleration, horizontal(desired_velocity), settings.velocity_halflife, dt);
  const float goal = yaw + wrap_angle(desired_yaw - yaw);
  spring_damper(yaw, yaw_velocity, goal, settings.facing_halflife, dt);
  yaw = wrap_angle(yaw);
}

void LocomotionController::predict(Vec3 desired_velocity, float desired_yaw, std::span<const float> times,
                                   std::span<Vec3> positions, std::span<float> yaws) const {
  const Vec3 dv = horizontal(desired_velocity);
  const float goal = yaw + wrap_angle(desired_yaw - yaw);
  for (std::size_t i = 0; i < times.size(); ++i) {
    Vec3 p = position, v = velocity, a = acceleration;
    velocity_spring(p, v, a, dv, settings.velocity_halflife, times[i]);
    float y = yaw, yv = yaw_velocity;
    spring_damper(y, yv, goal, settings.facing_halflife, times[i]);
    if (i < positions.size()) positions[i] = p;
    if (i < yaws.size()) yaws[i] = wrap_angle(y);
  }
}

void LocomotionController::teleport(Vec3 p, float new_yaw) {
  position = p;
  velocity = acceleration = Vec3::zero();
  yaw = wrap_angle(new_yaw);
  yaw_velocity = 0.0f;
}

Transform LocomotionController::root() const {
  return {from_axis_angle(Vec3::unit_y(), yaw), position, Vec3::one()};
}

// ---------------------------------------------------------------------------------------------
LeanModifier::LeanModifier(std::vector<BoneIndex> bones, std::vector<float> weights)
    : bones_(std::move(bones)), weights_(std::move(weights)) {
  weights_.resize(bones_.size(), 0.0f);
  priority = 5;
}

void LeanModifier::apply(PoseContext& ctx) {
  const Vec3 a = horizontal(acceleration);
  const float mag = length(a);
  Vec3 goal = Vec3::zero();
  if (mag > 1e-4f) goal = normalize(cross(Vec3::unit_y(), a)) * std::min(mag * radians_per_accel, max_lean);
  spring_damper(lean_, lean_vel_, goal, halflife, ctx.dt);
  const Vec3 lean_model = rotate(conjugate(ctx.world.rotation), lean_);
  for (std::size_t i = 0; i < bones_.size(); ++i) {
    if (ctx.skeleton->valid_index(bones_[i])) rotate_bone_model(ctx, bones_[i], lean_model * weights_[i]);
  }
}

// ---------------------------------------------------------------------------------------------
OrientationWarp::OrientationWarp(BoneIndex pelvis, std::vector<BoneIndex> spine, std::vector<float> spine_weights)
    : pelvis_(pelvis), spine_(std::move(spine)), weights_(std::move(spine_weights)) {
  weights_.resize(spine_.size(), 0.0f);
  priority = 4;
}

float OrientationWarp::angle_for(float yaw, Vec3 velocity, float min_speed) {
  const Vec3 v = horizontal(velocity);
  if (length(v) < min_speed) return 0.0f;
  float d = wrap_angle(std::atan2(v.x, v.z) - yaw);
  if (std::fabs(d) > kHalfPi) d = wrap_angle(d - kPi);  // back-pedal: warp the backwards gait
  return d;
}

void OrientationWarp::apply(PoseContext& ctx) {
  spring_damper(current_, vel_, clamp(angle, -max_angle, max_angle), halflife, ctx.dt);
  if (!ctx.skeleton->valid_index(pelvis_) || std::fabs(current_) < 1e-6f) return;
  const Vec3 up_model = normalize(ctx.world_dir_to_model(Vec3::unit_y()));
  rotate_bone_model(ctx, pelvis_, up_model * current_);
  for (std::size_t i = 0; i < spine_.size(); ++i) {
    if (ctx.skeleton->valid_index(spine_[i])) rotate_bone_model(ctx, spine_[i], up_model * (-current_ * weights_[i]));
  }
}

}  // namespace fd::proc
