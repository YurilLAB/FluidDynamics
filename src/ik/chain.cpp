#include "fd/ik/chain.hpp"

namespace fd::ik {

Result<Chain> Chain::from_bones(const Skeleton& skeleton, BoneIndex root, BoneIndex tip) {
  if (!skeleton.valid_index(root) || !skeleton.valid_index(tip)) return {Errc::out_of_range, "chain bone index"};
  Chain c;
  c.bones = skeleton.chain(root, tip);
  if (c.bones.size() < 2) {
    return {Errc::bad_hierarchy, "'" + skeleton.name(root) + "' is not a proper ancestor of '" + skeleton.name(tip) + "'"};
  }
  return c;
}

Result<Chain> Chain::from_names(const Skeleton& skeleton, std::string_view root, std::string_view tip) {
  const BoneIndex r = skeleton.find(root), t = skeleton.find(tip);
  if (r == kInvalidBone) return {Errc::not_found, "no bone '" + std::string(root) + "'"};
  if (t == kInvalidBone) return {Errc::not_found, "no bone '" + std::string(tip) + "'"};
  return from_bones(skeleton, r, t);
}

float Chain::length(std::span<const Transform> model) const {
  float l = 0.0f;
  for (std::size_t i = 0; i + 1 < bones.size(); ++i) {
    l += distance(model[static_cast<std::size_t>(bones[i])].translation, model[static_cast<std::size_t>(bones[i + 1])].translation);
  }
  return l;
}

namespace detail {

void chain_fk(const Skeleton& s, std::span<const BoneIndex> bones, std::size_t from, std::span<const Transform> local,
              std::span<Transform> model) {
  for (std::size_t j = from; j < bones.size(); ++j) {
    const auto b = static_cast<std::size_t>(bones[j]);
    const BoneIndex p = s.parent(bones[j]);
    model[b] = p == kInvalidBone ? local[b] : model[static_cast<std::size_t>(p)] * local[b];
  }
}

void blend_chain(const Skeleton& s, std::span<const BoneIndex> bones, std::span<const Transform> original, float weight,
                 std::span<Transform> local, std::span<Transform> model) {
  if (weight < 1.0f) {
    const float w = saturate(weight);
    for (std::size_t j = 0; j < bones.size(); ++j) {
      const auto b = static_cast<std::size_t>(bones[j]);
      local[b].rotation = nlerp(original[j].rotation, local[b].rotation, w);
    }
  }
  update_model_from(s, bones.front(), local, model);
}

void apply_limits(const Skeleton& s, std::span<const BoneIndex> bones, std::span<const JointLimit> limits,
                  std::span<Transform> local, std::span<Transform> model) {
  if (limits.size() != bones.size()) return;
  for (std::size_t j = 0; j < bones.size(); ++j) {
    const auto b = static_cast<std::size_t>(bones[j]);
    local[b].rotation = limits[j].apply(local[b].rotation, s.bind_local()[b].rotation);
  }
  chain_fk(s, bones, 0, local, model);
}

}  // namespace detail
}  // namespace fd::ik
