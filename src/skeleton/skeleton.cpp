#include "fd/skeleton/skeleton.hpp"

#include <algorithm>
#include <unordered_map>

namespace fd {

BoneIndex Skeleton::find(std::string_view name) const {
  auto it = std::lower_bound(sorted_names_.begin(), sorted_names_.end(), name,
                             [](const auto& entry, std::string_view n) { return entry.first < n; });
  if (it != sorted_names_.end() && it->first == name) return it->second;
  return kInvalidBone;
}

bool Skeleton::is_ancestor_or_self(BoneIndex ancestor, BoneIndex bone) const {
  if (!valid_index(ancestor) || !valid_index(bone)) return false;
  for (BoneIndex b = bone; b != kInvalidBone; b = parent(b)) {
    if (b == ancestor) return true;
    if (b < ancestor) return false;  // parents-first: ancestors always have lower indices
  }
  return false;
}

std::vector<BoneIndex> Skeleton::chain(BoneIndex root, BoneIndex tip) const {
  std::vector<BoneIndex> out;
  if (!is_ancestor_or_self(root, tip)) return out;
  for (BoneIndex b = tip; b != root; b = parent(b)) out.push_back(b);
  out.push_back(root);
  std::reverse(out.begin(), out.end());
  return out;
}

std::vector<BoneIndex> Skeleton::children(BoneIndex bone) const {
  std::vector<BoneIndex> out;
  for (std::size_t i = 0; i < parents_.size(); ++i) {
    if (parents_[i] == bone) out.push_back(static_cast<BoneIndex>(i));
  }
  return out;
}

int Skeleton::depth(BoneIndex bone) const {
  int d = 0;
  for (BoneIndex b = parent(bone); b != kInvalidBone; b = parent(b)) ++d;
  return d;
}

// ---------------------------------------------------------------------------------------------
SkeletonBuilder& SkeletonBuilder::add_bone(std::string name, std::string parent, const Transform& bind_local) {
  bones_.push_back({std::move(name), std::move(parent), bind_local});
  return *this;
}

SkeletonBuilder& SkeletonBuilder::add_bone(const BoneDesc& desc) {
  bones_.push_back(desc);
  return *this;
}

Result<Skeleton> SkeletonBuilder::build() const {
  const std::size_t n = bones_.size();
  if (n == 0) return {Errc::invalid_argument, "skeleton has no bones"};
  if (n > kMaxBones) return {Errc::out_of_range, "skeleton exceeds kMaxBones"};

  std::unordered_map<std::string, std::size_t> by_name;
  by_name.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    const BoneDesc& b = bones_[i];
    if (b.name.empty()) return {Errc::invalid_argument, "bone " + std::to_string(i) + " has an empty name"};
    if (!by_name.emplace(b.name, i).second) return {Errc::already_exists, "duplicate bone name '" + b.name + "'"};
    if (!is_finite(b.bind_local)) return {Errc::non_finite, "bone '" + b.name + "' has a non-finite bind transform"};
    const Vec3 s = b.bind_local.scale;
    if (std::fabs(s.x) < kEpsilon || std::fabs(s.y) < kEpsilon || std::fabs(s.z) < kEpsilon) {
      return {Errc::invalid_argument, "bone '" + b.name + "' has zero bind scale"};
    }
  }

  // Resolve parents and produce a parents-first order (stable DFS from roots in builder order).
  std::vector<std::size_t> parent_of(n, SIZE_MAX);
  std::vector<std::vector<std::size_t>> kids(n);
  std::vector<std::size_t> roots;
  for (std::size_t i = 0; i < n; ++i) {
    const BoneDesc& b = bones_[i];
    if (b.parent.empty()) {
      roots.push_back(i);
      continue;
    }
    auto it = by_name.find(b.parent);
    if (it == by_name.end()) return {Errc::not_found, "bone '" + b.name + "' has missing parent '" + b.parent + "'"};
    if (it->second == i) return {Errc::cycle_detected, "bone '" + b.name + "' is its own parent"};
    parent_of[i] = it->second;
    kids[it->second].push_back(i);
  }
  if (roots.empty()) return {Errc::cycle_detected, "skeleton has no root bone (cycle)"};

  std::vector<std::size_t> order;
  order.reserve(n);
  std::vector<std::size_t> stack;
  for (auto r = roots.rbegin(); r != roots.rend(); ++r) stack.push_back(*r);
  while (!stack.empty()) {
    const std::size_t i = stack.back();
    stack.pop_back();
    order.push_back(i);
    for (auto k = kids[i].rbegin(); k != kids[i].rend(); ++k) stack.push_back(*k);
  }
  if (order.size() != n) return {Errc::cycle_detected, "bone hierarchy contains a cycle"};

  // Keep builder order if it is already parents-first (predictable indices for authored rigs).
  bool already_sorted = true;
  for (std::size_t i = 0; i < n && already_sorted; ++i) {
    if (parent_of[i] != SIZE_MAX && parent_of[i] > i) already_sorted = false;
  }
  if (already_sorted) {
    for (std::size_t i = 0; i < n; ++i) order[i] = i;
  }

  std::vector<BoneIndex> new_index(n);
  for (std::size_t k = 0; k < n; ++k) new_index[order[k]] = static_cast<BoneIndex>(k);

  Skeleton s;
  s.names_.resize(n);
  s.parents_.resize(n);
  s.bind_local_.resize(n);
  s.bind_model_.resize(n);
  for (std::size_t k = 0; k < n; ++k) {
    const std::size_t i = order[k];
    s.names_[k] = bones_[i].name;
    s.parents_[k] = parent_of[i] == SIZE_MAX ? kInvalidBone : new_index[parent_of[i]];
    s.bind_local_[k] = bones_[i].bind_local;
    s.bind_local_[k].rotation = normalize(s.bind_local_[k].rotation);
  }
  for (std::size_t k = 0; k < n; ++k) {
    const BoneIndex p = s.parents_[k];
    s.bind_model_[k] = p == kInvalidBone ? s.bind_local_[k] : s.bind_model_[static_cast<std::size_t>(p)] * s.bind_local_[k];
  }
  s.sorted_names_.reserve(n);
  for (std::size_t k = 0; k < n; ++k) s.sorted_names_.emplace_back(s.names_[k], static_cast<BoneIndex>(k));
  std::sort(s.sorted_names_.begin(), s.sorted_names_.end());
  return s;
}

}  // namespace fd
