#pragma once
// Pose blending primitives. All functions allow `out` to alias either input.

#include <span>
#include <vector>

#include "fd/skeleton/bone_mask.hpp"
#include "fd/skeleton/pose.hpp"

namespace fd::anim {

/// out[i] = blend(a[i], b[i], t). Uses the SIMD kernel where available.
void blend_poses(std::span<const Transform> a, std::span<const Transform> b, float t, std::span<Transform> out);
/// Scalar reference implementation of blend_poses (kept for tests and benchmarks).
void blend_poses_scalar(std::span<const Transform> a, std::span<const Transform> b, float t, std::span<Transform> out);
/// Per-bone weight t * mask.weight(i).
void blend_poses_masked(std::span<const Transform> a, std::span<const Transform> b, float t, const BoneMask& mask,
                        std::span<Transform> out);

/// Additive delta of `source` relative to `reference`, in each bone's local space:
/// rotation = conj(ref) * src, translation = src - ref, scale = src / ref.
void make_additive(std::span<const Transform> source, std::span<const Transform> reference, std::span<Transform> delta);
/// out = base (+) delta * weight * mask: rotation = base * pow(delta, w), translation += delta * w,
/// scale *= lerp(1, delta, w).
void apply_additive(std::span<const Transform> base, std::span<const Transform> delta, float weight, const BoneMask& mask,
                    std::span<Transform> out);

/// N-way weighted blend (blend spaces). Rotations are summed in a common hemisphere then
/// normalised, which is order-independent and matches nlerp for two inputs.
class PoseAccumulator {
 public:
  void reset(std::size_t bone_count);
  void add(std::span<const Transform> pose, float weight);
  /// Writes the normalised result; bones with zero total weight take `fallback`.
  void finish(std::span<const Transform> fallback, std::span<Transform> out) const;
  float total_weight() const { return total_; }

 private:
  struct Acc {
    Quat rot{0, 0, 0, 0};
    Vec3 trans{};
    Vec3 scale{};
  };
  std::vector<Acc> acc_;
  std::vector<Quat> first_;
  float total_ = 0.0f;
  bool has_first_ = false;
};

}  // namespace fd::anim
