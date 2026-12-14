#include "fd/physics/physical_animation.hpp"

#include <algorithm>
#include <climits>

namespace fd::phys {

PhysicalAnimation::PhysicalAnimation(const Skeleton& skeleton, BoneMask simulated, std::vector<float> masses)
    : skeleton_(&skeleton),
      simulated_(std::move(simulated)),
      base_(BoneMask::uniform(skeleton, 0.0f)),
      masses_(std::move(masses)),
      hits_(skeleton.bone_count()) {
  priority = 40;
}

int PhysicalAnimation::tree_distance(BoneIndex a, BoneIndex b) const {
  const Skeleton& s = *skeleton_;
  int da = s.depth(a), db = s.depth(b), d = 0;
  while (da > db) { a = s.parent(a); --da; ++d; }
  while (db > da) { b = s.parent(b); --db; ++d; }
  while (a != b) {
    a = s.parent(a);
    b = s.parent(b);
    d += 2;
    if (a == kInvalidBone || b == kInvalidBone) return INT_MAX;
  }
  return d;
}

void PhysicalAnimation::hit(BoneIndex bone, Vec3 impulse, float strength, int spread, float recovery_seconds) {
  const Skeleton& s = *skeleton_;
  if (!s.valid_index(bone) || !is_finite(impulse)) return;
  for (std::size_t i = 0; i < s.bone_count(); ++i) {
    const auto b = static_cast<BoneIndex>(i);
    if (simulated_.weight(b) <= 0.0f) continue;
    const int d = tree_distance(bone, b);
    if (d > spread) continue;
    const float level = saturate(strength) * (1.0f - static_cast<float>(d) / static_cast<float>(spread + 1));
    Hit& h = hits_[i];
    const float current = h.remaining > 0.0f ? h.peak * (h.remaining / h.duration) : 0.0f;
    if (level >= current) h = {level, std::max(recovery_seconds, 1e-3f), std::max(recovery_seconds, 1e-3f)};
  }
  pending_impulses_.emplace_back(bone, impulse);
}

void PhysicalAnimation::apply(PoseContext& ctx) {
  const Skeleton& s = *ctx.skeleton;
  if (!built_) {
    if (!ragdoll.build(s, ctx.world, ctx.model, simulated_, masses_).is_ok()) return;
    ragdoll.set_all_weights(0.0f);
    built_ = true;
  }
  ragdoll.set_targets(ctx.world, ctx.model, ctx.dt);

  const float alpha = 1.0f - std::exp(-0.69314718f * ctx.dt / std::max(weight_halflife, 1e-4f));
  for (const RagdollParticle& p : ragdoll.particles()) {
    Hit& h = hits_[static_cast<std::size_t>(p.bone)];
    const float hit_w = h.remaining > 0.0f ? h.peak * (h.remaining / h.duration) : 0.0f;
    h.remaining = std::max(0.0f, h.remaining - ctx.dt);
    const float base = base_.empty() ? 0.0f : base_.weight(p.bone);
    const float target = limp_ ? 1.0f : std::max(base, hit_w);
    // Rise at once (an impact must act this frame), settle back smoothly.
    const float w = target > p.weight ? target : p.weight + (target - p.weight) * alpha;
    ragdoll.set_weight(p.bone, w < 1e-3f ? 0.0f : w);
  }
  for (const auto& [bone, impulse] : pending_impulses_) ragdoll.apply_impulse(bone, impulse);
  pending_impulses_.clear();

  ragdoll.update(ctx.dt, ground, spheres, capsules);
  ragdoll.write_pose(s, ctx.world, ctx.local, ctx.model);
}

}  // namespace fd::phys
