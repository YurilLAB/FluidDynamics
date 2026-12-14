#include "fd/skeleton/pose.hpp"

#include <cassert>

namespace fd {

Pose Pose::bind(const Skeleton& skeleton) {
  Pose p;
  p.local.assign(skeleton.bind_local().begin(), skeleton.bind_local().end());
  return p;
}

void local_to_model(const Skeleton& skeleton, std::span<const Transform> local, std::span<Transform> model) {
  update_model_from(skeleton, 0, local, model);
}

void update_model_from(const Skeleton& skeleton, BoneIndex first, std::span<const Transform> local,
                       std::span<Transform> model) {
  const std::size_t n = skeleton.bone_count();
  assert(local.size() >= n && model.size() >= n);
  const auto parents = skeleton.parents();
  for (std::size_t i = static_cast<std::size_t>(first < 0 ? 0 : first); i < n; ++i) {
    const BoneIndex p = parents[i];
    model[i] = p == kInvalidBone ? local[i] : model[static_cast<std::size_t>(p)] * local[i];
  }
}

void model_to_local(const Skeleton& skeleton, std::span<const Transform> model, std::span<Transform> local) {
  const std::size_t n = skeleton.bone_count();
  assert(local.size() >= n && model.size() >= n);
  const auto parents = skeleton.parents();
  for (std::size_t i = 0; i < n; ++i) {
    const BoneIndex p = parents[i];
    local[i] = p == kInvalidBone ? model[i] : to_local(model[static_cast<std::size_t>(p)], model[i]);
  }
}

void set_model_rotation(const Skeleton& skeleton, BoneIndex b, Quat model_rotation, std::span<Transform> local,
                        std::span<Transform> model) {
  const auto i = static_cast<std::size_t>(b);
  const BoneIndex p = skeleton.parent(b);
  const Quat parent_rot = p == kInvalidBone ? Quat::identity() : model[static_cast<std::size_t>(p)].rotation;
  local[i].rotation = normalize(conjugate(parent_rot) * model_rotation);
  model[i].rotation = normalize(parent_rot * local[i].rotation);
}

Status validate_pose(const Skeleton& skeleton, std::span<const Transform> local) {
  if (local.size() != skeleton.bone_count()) {
    return {Errc::size_mismatch, "pose has " + std::to_string(local.size()) + " bones, skeleton has " +
                                     std::to_string(skeleton.bone_count())};
  }
  for (std::size_t i = 0; i < local.size(); ++i) {
    if (!is_finite(local[i])) return {Errc::non_finite, "bone '" + skeleton.name(static_cast<BoneIndex>(i)) + "'"};
    const float len_sq = dot(local[i].rotation, local[i].rotation);
    if (std::fabs(len_sq - 1.0f) > 2e-3f) {
      return {Errc::invalid_argument, "bone '" + skeleton.name(static_cast<BoneIndex>(i)) + "' rotation not normalised"};
    }
  }
  return Status::ok();
}

int sanitize_pose(std::span<Transform> pose, std::span<const Transform> fallback) {
  int replaced = 0;
  for (std::size_t i = 0; i < pose.size(); ++i) {
    if (!is_finite(pose[i])) {
      pose[i] = i < fallback.size() ? fallback[i] : Transform::identity();
      ++replaced;
    } else {
      pose[i].rotation = normalize(pose[i].rotation);
    }
  }
  return replaced;
}

}  // namespace fd
