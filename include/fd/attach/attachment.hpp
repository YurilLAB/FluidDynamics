#pragma once
// Sockets and attachments.
//
// A Socket is a named frame on a bone (bone model transform * offset). An attachment is any
// object (weapon, tool, prop, scope on a rifle) whose world transform is derived from a socket
// or from another attachment. Each attachment carries its own grip frame, so a pistol and a
// rifle held by the same hand animation line up by their own grips:
//
//     object_world = parent_world * offset * inverse(grip)
//
// Attachments are resolved after the final pose (post-IK, post-physics), so they never lag or
// fight the procedural systems. Handles are generational: a stale handle is rejected, never
// silently aliased to a new object.

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "fd/skeleton/skeleton.hpp"

namespace fd::attach {

struct Socket {
  std::string name;
  BoneIndex bone = kInvalidBone;
  Transform offset;  // relative to the bone
};

class SocketSet {
 public:
  Status add(const Skeleton& skeleton, std::string name, std::string_view bone, const Transform& offset);
  int find(std::string_view name) const;
  std::size_t size() const { return sockets_.size(); }
  const Socket& socket(int i) const { return sockets_[static_cast<std::size_t>(i)]; }
  /// Socket frame in model space for the given model pose.
  Transform model_transform(int i, std::span<const Transform> model_pose) const;

 private:
  std::vector<Socket> sockets_;
};

enum Inherit : std::uint8_t {
  kInheritTranslation = 1,
  kInheritRotation = 2,
  kInheritScale = 4,
  kInheritAll = 7,
};

struct AttachParams {
  Transform offset;  // extra offset in the parent (socket) frame
  Transform grip;    // the object's grip frame, in object space
  std::uint8_t inherit = kInheritAll;
};

struct AttachmentHandle {
  std::uint32_t index = UINT32_MAX;
  std::uint32_t generation = 0;
  bool operator==(const AttachmentHandle&) const = default;
};

using OwnerId = std::uint32_t;
inline constexpr OwnerId kNoOwner = UINT32_MAX;

class AttachmentSystem {
 public:
  /// Registers a character (or anything with sockets). `sockets` must outlive the system.
  OwnerId register_owner(const SocketSet* sockets);
  /// Detaches everything attached to the owner (keeping world transforms) and frees the id.
  Status unregister_owner(OwnerId owner);
  /// Call every frame before update(): owner's world transform and final model pose. The pose
  /// span must stay valid until update() returns.
  Status set_owner_pose(OwnerId owner, const Transform& world, std::span<const Transform> model_pose);

  AttachmentHandle create(std::string name, const Transform& world = Transform::identity());
  /// Destroys the attachment; its children are detached and keep their world transform.
  Status destroy(AttachmentHandle h);
  bool alive(AttachmentHandle h) const;

  Status attach_to_socket(AttachmentHandle h, OwnerId owner, std::string_view socket, const AttachParams& params = {});
  /// Fails with cycle_detected if `parent` is `child` or one of its descendants.
  Status attach_to_attachment(AttachmentHandle child, AttachmentHandle parent, const AttachParams& params = {});
  /// Frees the attachment at its current world transform (no pop).
  Status detach(AttachmentHandle h);
  Status set_params(AttachmentHandle h, const AttachParams& params);
  /// Only for detached attachments.
  Status set_world(AttachmentHandle h, const Transform& world);

  /// Resolves every world transform, parents before children.
  void update();
  Result<Transform> world(AttachmentHandle h) const;
  bool is_attached(AttachmentHandle h) const;
  std::size_t count() const { return live_; }

 private:
  struct Owner {
    const SocketSet* sockets = nullptr;
    Transform world;
    std::span<const Transform> model;
    bool registered = false;
  };
  struct Node {
    std::string name;
    std::uint32_t generation = 0;
    bool alive = false;
    OwnerId owner = kNoOwner;   // parent is an owner's socket...
    int socket = -1;
    std::uint32_t parent = UINT32_MAX;  // ...or another node
    AttachParams params;
    Transform world;
  };
  Node* get(AttachmentHandle h);
  const Node* get(AttachmentHandle h) const;
  void detach_node(Node& n);
  Transform parent_world(const Node& n) const;
  void rebuild_order();

  std::vector<Owner> owners_;
  std::vector<Node> nodes_;
  std::vector<std::uint32_t> free_;
  std::vector<std::uint32_t> order_;
  std::vector<int> depth_;
  bool order_dirty_ = true;
  std::size_t live_ = 0;
};

}  // namespace fd::attach
