#pragma once
// Procedural aim offset: turns a chain (pelvis..spine..head, or spine..hand) so that an aim
// axis on its last bone points at a world target, spreading the rotation over the chain by
// weight. Replaces a grid of authored aim poses for most cases, and works on any skeleton.

#include <vector>

#include "fd/skeleton/modifier.hpp"

namespace fd::proc {

class AimModifier final : public PoseModifier {
 public:
  /// `chain` root to tip; `weights` share of the turn per bone (normalised internally).
  /// `aim_bone` is usually chain.back() (head) or a hand/weapon bone below it; `aim_axis` is in
  /// the aim bone's local frame (e.g. the head's forward).
  AimModifier(std::vector<BoneIndex> chain, std::vector<float> weights, BoneIndex aim_bone, Vec3 aim_axis);

  Vec3 target;                        // world space
  float max_angle = deg_to_rad(80.0f);  // total turn limit
  float halflife = 0.08f;

  std::string_view name() const override { return "aim"; }
  void apply(PoseContext& ctx) override;
  /// Angle between the aim axis and the target direction after the last apply().
  float last_error() const { return error_; }

 private:
  std::vector<BoneIndex> chain_;
  std::vector<float> weights_;
  BoneIndex aim_bone_;
  Vec3 aim_axis_;
  Quat smoothed_ = Quat::identity();
  Vec3 smoothed_vel_;
  float error_ = 0.0f;
};

}  // namespace fd::proc
