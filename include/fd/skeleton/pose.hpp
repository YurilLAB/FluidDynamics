#pragma once
// Poses are flat arrays of transforms indexed by BoneIndex. A "local" pose is relative to each
// bone's parent (what animation produces); a "model" pose is relative to the character root
// (what IK, attachments and rendering consume).

#include <span>
#include <vector>

#include "fd/core/status.hpp"
#include "fd/skeleton/skeleton.hpp"

namespace fd {

struct Pose {
  std::vector<Transform> local;

  Pose() = default;
  explicit Pose(std::size_t bone_count) : local(bone_count) {}
  /// The skeleton's bind (rest) pose.
  static Pose bind(const Skeleton& skeleton);

  std::size_t size() const { return local.size(); }
  Transform& operator[](BoneIndex b) { return local[static_cast<std::size_t>(b)]; }
  const Transform& operator[](BoneIndex b) const { return local[static_cast<std::size_t>(b)]; }
};

/// model[i] = model[parent(i)] * local[i], in one forward pass.
void local_to_model(const Skeleton& skeleton, std::span<const Transform> local, std::span<Transform> model);
/// Recomputes model transforms for `first` and every later bone. Because bones are
/// parents-first this refreshes the whole subtree of `first`; unrelated later bones are
/// recomputed to identical values. Allocation-free.
void update_model_from(const Skeleton& skeleton, BoneIndex first, std::span<const Transform> local,
                       std::span<Transform> model);
/// local[i] = to_local(model[parent(i)], model[i]).
void model_to_local(const Skeleton& skeleton, std::span<const Transform> model, std::span<Transform> local);

/// Sets bone `b` so that its model-space rotation becomes `model_rotation`, writing the local
/// rotation and the model rotation. Children are NOT refreshed (call update_model_from).
void set_model_rotation(const Skeleton& skeleton, BoneIndex b, Quat model_rotation, std::span<Transform> local,
                        std::span<Transform> model);

/// Checks sizes, finiteness and quaternion normalisation (|q| within 1e-3 of 1).
Status validate_pose(const Skeleton& skeleton, std::span<const Transform> local);
/// Replaces every non-finite bone of `pose` with the same bone of `fallback` and renormalises
/// rotations. Returns the number of bones replaced.
int sanitize_pose(std::span<Transform> pose, std::span<const Transform> fallback);

}  // namespace fd
