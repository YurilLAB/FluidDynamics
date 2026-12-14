#include "fd/attach/attachment.hpp"

#include <algorithm>

namespace fd::attach {

Status SocketSet::add(const Skeleton& skeleton, std::string name, std::string_view bone, const Transform& offset) {
  if (name.empty()) return {Errc::invalid_argument, "socket name is empty"};
  if (find(name) >= 0) return {Errc::already_exists, "socket '" + name + "' exists"};
  const BoneIndex b = skeleton.find(bone);
  if (b == kInvalidBone) return {Errc::not_found, "socket '" + name + "': no bone '" + std::string(bone) + "'"};
  if (!is_finite(offset)) return {Errc::non_finite, "socket '" + name + "' offset"};
  sockets_.push_back({std::move(name), b, offset});
  return Status::ok();
}

int SocketSet::find(std::string_view name) const {
  for (std::size_t i = 0; i < sockets_.size(); ++i) {
    if (sockets_[i].name == name) return static_cast<int>(i);
  }
  return -1;
}

Transform SocketSet::model_transform(int i, std::span<const Transform> model_pose) const {
  const Socket& s = sockets_[static_cast<std::size_t>(i)];
  return model_pose[static_cast<std::size_t>(s.bone)] * s.offset;
}

// ---------------------------------------------------------------------------------------------
OwnerId AttachmentSystem::register_owner(const SocketSet* sockets) {
  for (std::size_t i = 0; i < owners_.size(); ++i) {
    if (!owners_[i].registered) {
      owners_[i] = {sockets, Transform::identity(), {}, true};
      return static_cast<OwnerId>(i);
    }
  }
  owners_.push_back({sockets, Transform::identity(), {}, true});
  return static_cast<OwnerId>(owners_.size() - 1);
}

Status AttachmentSystem::unregister_owner(OwnerId owner) {
  if (owner >= owners_.size() || !owners_[owner].registered) return {Errc::not_found, "unknown owner"};
  for (Node& n : nodes_) {
    if (n.alive && n.owner == owner) detach_node(n);
  }
  owners_[owner] = Owner{};
  return Status::ok();
}

Status AttachmentSystem::set_owner_pose(OwnerId owner, const Transform& world, std::span<const Transform> model_pose) {
  if (owner >= owners_.size() || !owners_[owner].registered) return {Errc::not_found, "unknown owner"};
  owners_[owner].world = world;
  owners_[owner].model = model_pose;
  return Status::ok();
}

AttachmentHandle AttachmentSystem::create(std::string name, const Transform& world) {
  std::uint32_t idx;
  if (!free_.empty()) {
    idx = free_.back();
    free_.pop_back();
  } else {
    idx = static_cast<std::uint32_t>(nodes_.size());
    nodes_.emplace_back();
  }
  Node& n = nodes_[idx];
  const std::uint32_t gen = n.generation + 1;
  n = Node{};
  n.name = std::move(name);
  n.generation = gen;
  n.alive = true;
  n.world = world;
  ++live_;
  order_dirty_ = true;
  return {idx, gen};
}

AttachmentSystem::Node* AttachmentSystem::get(AttachmentHandle h) {
  if (h.index >= nodes_.size()) return nullptr;
  Node& n = nodes_[h.index];
  return n.alive && n.generation == h.generation ? &n : nullptr;
}

const AttachmentSystem::Node* AttachmentSystem::get(AttachmentHandle h) const {
  return const_cast<AttachmentSystem*>(this)->get(h);
}

bool AttachmentSystem::alive(AttachmentHandle h) const { return get(h) != nullptr; }

void AttachmentSystem::detach_node(Node& n) {
  n.owner = kNoOwner;
  n.socket = -1;
  n.parent = UINT32_MAX;
  order_dirty_ = true;
}

Status AttachmentSystem::destroy(AttachmentHandle h) {
  Node* n = get(h);
  if (n == nullptr) return {Errc::not_found, "stale or invalid attachment handle"};
  for (Node& c : nodes_) {
    if (c.alive && c.parent == h.index) detach_node(c);  // world already current from last update
  }
  n->alive = false;
  free_.push_back(h.index);
  --live_;
  order_dirty_ = true;
  return Status::ok();
}

Status AttachmentSystem::attach_to_socket(AttachmentHandle h, OwnerId owner, std::string_view socket,
                                          const AttachParams& params) {
  Node* n = get(h);
  if (n == nullptr) return {Errc::not_found, "stale or invalid attachment handle"};
  if (owner >= owners_.size() || !owners_[owner].registered) return {Errc::not_found, "unknown owner"};
  const int s = owners_[owner].sockets ? owners_[owner].sockets->find(socket) : -1;
  if (s < 0) return {Errc::not_found, "no socket '" + std::string(socket) + "'"};
  if (!is_finite(params.offset) || !is_finite(params.grip)) return {Errc::non_finite, "attach params"};
  detach_node(*n);
  n->owner = owner;
  n->socket = s;
  n->params = params;
  return Status::ok();
}

Status AttachmentSystem::attach_to_attachment(AttachmentHandle child, AttachmentHandle parent, const AttachParams& params) {
  Node* c = get(child);
  if (c == nullptr || get(parent) == nullptr) return {Errc::not_found, "stale or invalid attachment handle"};
  for (std::uint32_t p = parent.index; p != UINT32_MAX; p = nodes_[p].parent) {
    if (p == child.index) return {Errc::cycle_detected, "attaching '" + c->name + "' would create a cycle"};
  }
  if (!is_finite(params.offset) || !is_finite(params.grip)) return {Errc::non_finite, "attach params"};
  detach_node(*c);
  c->parent = parent.index;
  c->params = params;
  return Status::ok();
}

Status AttachmentSystem::detach(AttachmentHandle h) {
  Node* n = get(h);
  if (n == nullptr) return {Errc::not_found, "stale or invalid attachment handle"};
  detach_node(*n);
  return Status::ok();
}

Status AttachmentSystem::set_params(AttachmentHandle h, const AttachParams& params) {
  Node* n = get(h);
  if (n == nullptr) return {Errc::not_found, "stale or invalid attachment handle"};
  if (!is_finite(params.offset) || !is_finite(params.grip)) return {Errc::non_finite, "attach params"};
  n->params = params;
  return Status::ok();
}

Status AttachmentSystem::set_world(AttachmentHandle h, const Transform& world) {
  Node* n = get(h);
  if (n == nullptr) return {Errc::not_found, "stale or invalid attachment handle"};
  if (n->owner != kNoOwner || n->parent != UINT32_MAX) return {Errc::invalid_argument, "attachment is attached"};
  n->world = world;
  return Status::ok();
}

bool AttachmentSystem::is_attached(AttachmentHandle h) const {
  const Node* n = get(h);
  return n != nullptr && (n->owner != kNoOwner || n->parent != UINT32_MAX);
}

Result<Transform> AttachmentSystem::world(AttachmentHandle h) const {
  const Node* n = get(h);
  if (n == nullptr) return {Errc::not_found, "stale or invalid attachment handle"};
  return n->world;
}

Transform AttachmentSystem::parent_world(const Node& n) const {
  if (n.parent != UINT32_MAX) return nodes_[n.parent].world;
  const Owner& o = owners_[n.owner];
  if (o.model.empty() || o.sockets == nullptr) return o.world;
  return o.world * o.sockets->model_transform(n.socket, o.model);
}

void AttachmentSystem::rebuild_order() {
  depth_.assign(nodes_.size(), 0);
  order_.clear();
  for (std::uint32_t i = 0; i < nodes_.size(); ++i) {
    if (!nodes_[i].alive) continue;
    int d = 0;
    for (std::uint32_t p = nodes_[i].parent; p != UINT32_MAX; p = nodes_[p].parent) ++d;
    depth_[i] = d;
    order_.push_back(i);
  }
  std::stable_sort(order_.begin(), order_.end(), [this](std::uint32_t a, std::uint32_t b) { return depth_[a] < depth_[b]; });
  order_dirty_ = false;
}

void AttachmentSystem::update() {
  if (order_dirty_) rebuild_order();
  for (std::uint32_t i : order_) {
    Node& n = nodes_[i];
    if (n.owner == kNoOwner && n.parent == UINT32_MAX) continue;  // free object keeps its world
    Transform pw = parent_world(n);
    if (n.params.inherit != kInheritAll) {
      if (!(n.params.inherit & kInheritTranslation)) pw.translation = Vec3::zero();
      if (!(n.params.inherit & kInheritRotation)) pw.rotation = Quat::identity();
      if (!(n.params.inherit & kInheritScale)) pw.scale = Vec3::one();
    }
    n.world = pw * n.params.offset * inverse(n.params.grip);
  }
}

}  // namespace fd::attach
