#pragma once
// PhysicalAnimation: the ragdoll as a PoseModifier, blending physics with authored animation.
//
//   * Base weights give a permanent partial ragdoll (e.g. loose arms, 0.3 on the spine).
//   * hit() raises the weights around the struck bone (falling off through the hierarchy),
//     applies the impulse, and lets the weights fall back over `recovery_seconds` so the body
//     reacts physically and then recovers into the animation.
//   * go_limp() hands the whole body to physics (death, knock-down); go_limp(false) recovers.

#include <vector>

#include "fd/physics/ragdoll.hpp"
#include "fd/skeleton/modifier.hpp"

namespace fd::phys {

class PhysicalAnimation final : public PoseModifier {
 public:
  /// `simulated` selects ragdoll bones (e.g. everything except fingers and the root locator);
  /// `masses` are relative per-bone weights, scaled to ragdoll.settings.total_mass.
  PhysicalAnimation(const Skeleton& skeleton, BoneMask simulated, std::vector<float> masses = {});

  Ragdoll ragdoll;
  const proc::GroundQuery* ground = nullptr;
  std::vector<SphereCollider> spheres;
  std::vector<CapsuleCollider> capsules;
  float weight_halflife = 0.08f;  // how quickly physics weights follow their targets

  /// Resting physics weight per bone. Unlike masks elsewhere, an empty mask here means "no
  /// physics" (all 0), never "everything fully simulated" — use go_limp() for that.
  void set_base_weights(BoneMask weights) { base_ = std::move(weights); }
  /// Impulse at `bone` (world, kg m/s); weights within `spread` bones rise to `strength`.
  void hit(BoneIndex bone, Vec3 impulse, float strength = 1.0f, int spread = 2, float recovery_seconds = 1.0f);
  void go_limp(bool limp) { limp_ = limp; }
  bool limp() const { return limp_; }
  /// Current (smoothed) physics weight of a bone.
  float physics_weight(BoneIndex bone) const { return ragdoll.weight(bone); }

  std::string_view name() const override { return "physical_animation"; }
  void apply(PoseContext& ctx) override;

 private:
  struct Hit {
    float peak = 0.0f;
    float remaining = 0.0f;
    float duration = 1.0f;
  };
  int tree_distance(BoneIndex a, BoneIndex b) const;

  const Skeleton* skeleton_;
  BoneMask simulated_;
  BoneMask base_;
  std::vector<float> masses_;
  std::vector<Hit> hits_;  // per bone
  std::vector<std::pair<BoneIndex, Vec3>> pending_impulses_;
  bool built_ = false;
  bool limp_ = false;
};

}  // namespace fd::phys
