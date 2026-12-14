#include "fd/procedural/aim.hpp"

#include "fd/procedural/spring.hpp"

namespace fd::proc {

AimModifier::AimModifier(std::vector<BoneIndex> chain, std::vector<float> weights, BoneIndex aim_bone, Vec3 aim_axis)
    : chain_(std::move(chain)), weights_(std::move(weights)), aim_bone_(aim_bone), aim_axis_(normalize(aim_axis)) {
  weights_.resize(chain_.size(), 0.0f);
  float sum = 0.0f;
  for (float w : weights_) sum += w;
  if (sum > 0.0f) {
    for (float& w : weights_) w /= sum;
  }
  priority = 30;
}

void AimModifier::apply(PoseContext& ctx) {
  const Skeleton& s = *ctx.skeleton;
  if (!s.valid_index(aim_bone_) || chain_.empty()) return;
  const auto ai = static_cast<std::size_t>(aim_bone_);
  auto aim_dir = [&] {
    const Vec3 to = ctx.world_to_model(target) - ctx.model[ai].translation;
    return normalize(to, rotate(ctx.model[ai].rotation, aim_axis_));
  };
  const Vec3 fwd = normalize(rotate(ctx.model[ai].rotation, aim_axis_));
  Quat goal = from_to(fwd, aim_dir());
  const float a = angle(goal);
  if (a > max_angle && a > 0.0f) goal = pow(goal, max_angle / a);
  spring_damper(smoothed_, smoothed_vel_, goal, halflife, ctx.dt);

  for (std::size_t k = 0; k < chain_.size(); ++k) {
    const BoneIndex b = chain_[k];
    if (!s.valid_index(b) || weights_[k] <= 0.0f) continue;
    const auto bi = static_cast<std::size_t>(b);
    set_model_rotation(s, b, normalize(pow(smoothed_, weights_[k]) * ctx.model[bi].rotation), ctx.local, ctx.model);
    ctx.refresh_model(b);
  }
  error_ = safe_acos(dot(normalize(rotate(ctx.model[ai].rotation, aim_axis_)), aim_dir()));
}

}  // namespace fd::proc
