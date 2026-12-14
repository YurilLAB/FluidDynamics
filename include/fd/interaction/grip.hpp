#pragma once
// Procedural object interaction: hands find grip frames on object geometry, arms reach them
// with IK (with smooth grab / release), and fingers curl until they touch the handle.
//
// Objects describe themselves with handle shapes and grip points in object space, so a new
// prop needs data, not new animation. A grip target can live in world space (a ladder rung, a
// door handle) or on a bone of the same character (the second hand on a rifle held by the
// first), in which case it is evaluated from the current pose with zero frame lag.

#include <optional>
#include <string>
#include <vector>

#include "fd/skeleton/modifier.hpp"

namespace fd::interact {

/// A cylindrical handle (bars, grips, rungs) along its local +Y axis.
struct CylinderHandle {
  Transform frame;          // in object space; +Y is the axis, origin at the centre
  float radius = 0.02f;
  float half_length = 0.1f;
};

/// Closest grip frame on the handle to `hand_world`: the origin is on the handle's surface
/// nearest the hand (clamped to the handle's length), +Y runs along the axis and +Z points from
/// the axis towards the hand. Match it with a palm frame whose +Z leaves the back of the hand.
Transform grip_on_cylinder(const CylinderHandle& handle, const Transform& object_world, Vec3 hand_world);

struct FingerChain {
  std::vector<BoneIndex> bones;  // base joint .. tip bone (tip is only measured, not rotated)
  std::vector<Vec3> curl_axis;   // per bone, in that bone's local frame
  float max_curl = deg_to_rad(95.0f);  // per joint at full curl
  /// Builds a chain whose joints all curl about one model-space axis of the bind pose.
  static FingerChain make(const Skeleton& skeleton, std::vector<BoneIndex> bones, Vec3 curl_axis_model,
                          float max_curl = deg_to_rad(95.0f));
};

/// Curls each finger from its current pose until one of its segments touches a cylinder (axis
/// through `axis_point` along unit `axis_dir`, model space) of the given radius; a finger that
/// cannot reach stops at its closest approach. `amount` scales the result (0 = untouched,
/// 1 = in contact). Returns the mean |closest segment distance - radius| in metres.
float curl_fingers_to_cylinder(const Skeleton& skeleton, std::span<const FingerChain> fingers, Vec3 axis_point,
                               Vec3 axis_dir, float radius, float amount, std::span<Transform> local,
                               std::span<Transform> model);

enum class Hand { Left = 0, Right = 1 };

struct ArmSetup {
  BoneIndex upper = kInvalidBone, lower = kInvalidBone, hand = kInvalidBone;
  Transform palm;  // palm centre relative to the hand bone: +Z out of the back of the hand, +Y along a held handle
  std::vector<FingerChain> fingers;
};

struct GripTarget {
  enum class Space { World, Bone };
  Space space = Space::World;
  BoneIndex bone = kInvalidBone;   // Space::Bone: object frame relative to this bone
  Transform object;                // object frame (world, or relative to `bone`)
  Transform grip;                  // where the palm goes, in object space
  std::optional<CylinderHandle> handle;  // fingers wrap this if present
};

/// Moves up to two hands onto grip targets. Weights ease in and out, so grabbing and releasing
/// blend from and back to the animation.
class GripController final : public PoseModifier {
 public:
  GripController(ArmSetup left, ArmSetup right);

  void grab(Hand hand, const GripTarget& target, float blend_seconds = 0.25f);
  void release(Hand hand, float blend_seconds = 0.25f);
  void set_target(Hand hand, const GripTarget& target);
  float grip_weight(Hand hand) const { return hands_[static_cast<int>(hand)].weight; }
  /// World frame the palm is being driven to (valid while the weight is > 0).
  const Transform& palm_goal(Hand hand) const { return hands_[static_cast<int>(hand)].goal; }
  float finger_error(Hand hand) const { return hands_[static_cast<int>(hand)].finger_error; }

  std::string_view name() const override { return "grip"; }
  void apply(PoseContext& ctx) override;

 private:
  struct HandState {
    ArmSetup arm;
    GripTarget target;
    float weight = 0.0f;
    float goal_weight = 0.0f;
    float rate = 0.0f;
    Transform goal;
    float finger_error = 0.0f;
  };
  HandState hands_[2];
};

}  // namespace fd::interact
