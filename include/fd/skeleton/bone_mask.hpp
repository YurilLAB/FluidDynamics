#pragma once
// Per-bone weights in [0, 1] used by layers and modifiers (e.g. "upper body only").

#include <span>
#include <string_view>
#include <vector>

#include "fd/skeleton/skeleton.hpp"

namespace fd {

class BoneMask {
 public:
  BoneMask() = default;  // empty mask == weight 1 for every bone
  static BoneMask uniform(const Skeleton& skeleton, float weight);
  /// `weight` on `root` and all its descendants, 0 elsewhere.
  static BoneMask subtree(const Skeleton& skeleton, BoneIndex root, float weight = 1.0f);
  /// Like subtree(), but ramps from `start_weight` at `root` up to 1 over `ramp_depth` levels;
  /// used to spread a layer gradually up a spine instead of switching at one bone.
  static BoneMask subtree_ramp(const Skeleton& skeleton, BoneIndex root, float start_weight, int ramp_depth);

  bool empty() const { return weights_.empty(); }
  std::size_t size() const { return weights_.size(); }
  float weight(BoneIndex b) const { return weights_.empty() ? 1.0f : weights_[static_cast<std::size_t>(b)]; }
  void set(BoneIndex b, float w);
  std::span<const float> weights() const { return weights_; }

  BoneMask inverted() const;
  /// Per-bone max / product of two masks of the same skeleton.
  static BoneMask combine_max(const BoneMask& a, const BoneMask& b);
  static BoneMask combine_mul(const BoneMask& a, const BoneMask& b);

 private:
  std::vector<float> weights_;
};

}  // namespace fd
