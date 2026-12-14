#include "fd/skeleton/bone_mask.hpp"

#include <algorithm>

namespace fd {

BoneMask BoneMask::uniform(const Skeleton& skeleton, float weight) {
  BoneMask m;
  m.weights_.assign(skeleton.bone_count(), saturate(weight));
  return m;
}

BoneMask BoneMask::subtree(const Skeleton& skeleton, BoneIndex root, float weight) {
  BoneMask m = uniform(skeleton, 0.0f);
  if (!skeleton.valid_index(root)) return m;
  const float w = saturate(weight);
  for (std::size_t i = 0; i < skeleton.bone_count(); ++i) {
    if (skeleton.is_ancestor_or_self(root, static_cast<BoneIndex>(i))) m.weights_[i] = w;
  }
  return m;
}

BoneMask BoneMask::subtree_ramp(const Skeleton& skeleton, BoneIndex root, float start_weight, int ramp_depth) {
  BoneMask m = uniform(skeleton, 0.0f);
  if (!skeleton.valid_index(root)) return m;
  const int root_depth = skeleton.depth(root);
  for (std::size_t i = 0; i < skeleton.bone_count(); ++i) {
    const auto b = static_cast<BoneIndex>(i);
    if (!skeleton.is_ancestor_or_self(root, b)) continue;
    const int d = skeleton.depth(b) - root_depth;
    const float t = ramp_depth <= 0 ? 1.0f : saturate(static_cast<float>(d) / static_cast<float>(ramp_depth));
    m.weights_[i] = lerp(saturate(start_weight), 1.0f, t);
  }
  return m;
}

void BoneMask::set(BoneIndex b, float w) {
  if (b >= 0 && static_cast<std::size_t>(b) < weights_.size()) weights_[static_cast<std::size_t>(b)] = saturate(w);
}

BoneMask BoneMask::inverted() const {
  BoneMask m = *this;
  for (float& w : m.weights_) w = 1.0f - w;
  return m;
}

BoneMask BoneMask::combine_max(const BoneMask& a, const BoneMask& b) {
  if (a.empty() || b.empty()) return {};
  BoneMask m = a;
  const std::size_t n = std::min(a.size(), b.size());
  for (std::size_t i = 0; i < n; ++i) m.weights_[i] = std::max(a.weights_[i], b.weights_[i]);
  return m;
}

BoneMask BoneMask::combine_mul(const BoneMask& a, const BoneMask& b) {
  if (a.empty()) return b;
  if (b.empty()) return a;
  BoneMask m = a;
  const std::size_t n = std::min(a.size(), b.size());
  for (std::size_t i = 0; i < n; ++i) m.weights_[i] = a.weights_[i] * b.weights_[i];
  return m;
}

}  // namespace fd
