#pragma once
// Skeleton: an immutable bone hierarchy shared by every instance of a character.
//
// Bones are stored parents-first (a parent's index is always lower than its children's), so a
// single forward pass evaluates model-space transforms and no recursion is needed anywhere.

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "fd/core/math.hpp"
#include "fd/core/status.hpp"

namespace fd {

using BoneIndex = std::int32_t;
inline constexpr BoneIndex kInvalidBone = -1;
inline constexpr std::size_t kMaxBones = 4096;

/// One bone as given to SkeletonBuilder. `parent` is a bone name; empty means root.
struct BoneDesc {
  std::string name;
  std::string parent;
  Transform bind_local;  // rest pose relative to the parent
};

class Skeleton {
 public:
  Skeleton() = default;

  std::size_t bone_count() const { return parents_.size(); }
  bool empty() const { return parents_.empty(); }
  bool valid_index(BoneIndex b) const { return b >= 0 && static_cast<std::size_t>(b) < parents_.size(); }

  BoneIndex parent(BoneIndex b) const { return parents_[static_cast<std::size_t>(b)]; }
  std::span<const BoneIndex> parents() const { return parents_; }
  const std::string& name(BoneIndex b) const { return names_[static_cast<std::size_t>(b)]; }
  /// Index of the bone with this exact name, or kInvalidBone.
  BoneIndex find(std::string_view name) const;

  std::span<const Transform> bind_local() const { return bind_local_; }
  std::span<const Transform> bind_model() const { return bind_model_; }

  /// True when `ancestor` is `bone` or one of its ancestors.
  bool is_ancestor_or_self(BoneIndex ancestor, BoneIndex bone) const;
  /// Bones from `root` down to `tip` inclusive, or empty if `root` is not an ancestor of `tip`.
  std::vector<BoneIndex> chain(BoneIndex root, BoneIndex tip) const;
  /// Direct children of `bone`, in index order.
  std::vector<BoneIndex> children(BoneIndex bone) const;
  /// Number of bones between `bone` and its root (a root has depth 0).
  int depth(BoneIndex bone) const;

 private:
  friend class SkeletonBuilder;
  std::vector<std::string> names_;
  std::vector<BoneIndex> parents_;
  std::vector<Transform> bind_local_;
  std::vector<Transform> bind_model_;
  std::vector<std::pair<std::string, BoneIndex>> sorted_names_;  // for find()
};

/// Collects bones in any order and produces a validated, parents-first Skeleton.
class SkeletonBuilder {
 public:
  SkeletonBuilder& add_bone(std::string name, std::string parent, const Transform& bind_local);
  SkeletonBuilder& add_bone(const BoneDesc& desc);
  std::size_t size() const { return bones_.size(); }

  /// Fails on empty input, duplicate or empty names, missing parents, cycles, non-finite or
  /// zero-scale bind transforms, or more than kMaxBones bones. Builder order is kept where it
  /// is already parents-first.
  Result<Skeleton> build() const;

 private:
  std::vector<BoneDesc> bones_;
};

}  // namespace fd
