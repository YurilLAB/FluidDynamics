#pragma once
// Runtime animation retargeting between skeletons with different proportions, bone counts and
// bind orientations.
//
// Rotations transfer as model-space deltas from each skeleton's bind pose:
//     dst_model_rot = src_model_rot * conj(src_bind_model_rot) * dst_bind_model_rot
// so a bone that turns 30 degrees about the source's model X turns 30 degrees about the
// target's model X, whatever the two rigs' local bone axes are. For this to be meaningful the
// two bind poses must match in shape (both T-pose or both A-pose); bones the map leaves out
// keep the target's bind relation to their parent. The root-motion bone's translation is
// scaled by the ratio of hip heights so strides fit the new legs.

#include <span>
#include <string>
#include <utility>
#include <vector>

#include "fd/anim/clip.hpp"

namespace fd::retarget {

struct BoneMap {
  std::vector<BoneIndex> target_to_source;  // per target bone, kInvalidBone if unmapped

  /// Maps bones with identical names, then applies (target name, source name) overrides.
  static BoneMap by_name(const Skeleton& source, const Skeleton& target,
                         std::span<const std::pair<std::string, std::string>> overrides = {});
  std::size_t mapped_count() const;
};

class Retargeter {
 public:
  /// `source_hips` / `target_hips`: the bone whose translation carries root motion / pelvis
  /// height (usually the pelvis). Fails if the map's size doesn't match the target.
  Status init(const Skeleton& source, const Skeleton& target, BoneMap map, BoneIndex source_hips, BoneIndex target_hips);

  /// Converts one source local pose into a target local pose. Allocation-free after init.
  void retarget(std::span<const Transform> source_local, std::span<Transform> target_local);
  /// Resamples a whole clip at `sample_rate` Hz into a clip for the target skeleton.
  anim::AnimationClip retarget_clip(const anim::AnimationClip& clip, float sample_rate = 30.0f);

  float scale() const { return scale_; }

 private:
  const Skeleton* src_ = nullptr;
  const Skeleton* dst_ = nullptr;
  BoneMap map_;
  BoneIndex src_hips_ = kInvalidBone, dst_hips_ = kInvalidBone;
  float scale_ = 1.0f;
  std::vector<Transform> src_model_, dst_model_;
};

}  // namespace fd::retarget
