#pragma once
// IK chains, joint limits and shared solver types. Every solver works on a model-space pose
// (positions and rotations relative to the character root) and writes the result back into
// both the local and the model pose, so they compose with each other and with the rest of the
// pipeline. None of them assumes a particular skeleton or identity bind rotations.

#include <optional>
#include <span>
#include <vector>

#include "fd/skeleton/pose.hpp"

namespace fd::ik {

/// Rotation limit for one joint, relative to a reference local rotation (normally the bind
/// pose), with axes given in the bone's reference frame.
struct JointLimit {
  enum class Type : std::uint8_t { None, Hinge, Cone };
  Type type = Type::None;
  Vec3 axis = Vec3::unit_x();  // hinge axis, or the twist axis of a cone
  float min_angle = -kPi;      // hinge
  float max_angle = kPi;
  float swing_limit = kPi;     // cone: max angle the twist axis may swing away
  float twist_min = -kPi;      // cone: twist range about the axis
  float twist_max = kPi;

  static JointLimit hinge(Vec3 axis, float min_angle, float max_angle);
  static JointLimit cone(Vec3 twist_axis, float swing_limit, float twist_min = -kPi, float twist_max = kPi);
  /// Returns the closest allowed local rotation.
  Quat apply(Quat local_rotation, Quat reference) const;
  /// True when `local_rotation` is within the limit (with `tolerance` radians of slack).
  bool satisfied(Quat local_rotation, Quat reference, float tolerance = 1e-3f) const;
};

/// Bones from a root down to a tip (each an ancestor of the next).
struct Chain {
  std::vector<BoneIndex> bones;
  static Result<Chain> from_bones(const Skeleton& skeleton, BoneIndex root, BoneIndex tip);
  static Result<Chain> from_names(const Skeleton& skeleton, std::string_view root, std::string_view tip);
  std::size_t size() const { return bones.size(); }
  BoneIndex root() const { return bones.front(); }
  BoneIndex tip() const { return bones.back(); }
  /// Sum of segment lengths in the given model pose.
  float length(std::span<const Transform> model) const;
};

struct SolveResult {
  float error = 0.0f;      // distance from the tip to the target after solving, metres
  int iterations = 0;
  bool reachable = true;   // target within the chain's reach
  bool converged = false;  // error within tolerance
};

struct ChainSolveParams {
  int max_iterations = 20;
  float tolerance = 1e-3f;           // metres
  float weight = 1.0f;               // blend of the solved pose against the input pose
  std::optional<Vec3> pole;          // model space; interior joints bend towards it (FABRIK)
  std::optional<Quat> tip_rotation;  // model space; otherwise the tip keeps its input rotation
  std::span<const JointLimit> limits;  // empty, or one per chain bone
  float max_step_angle = kPi;        // CCD damping: max rotation per joint per iteration
};

namespace detail {
/// Re-evaluates model transforms along the chain from chain index `from` onward.
void chain_fk(const Skeleton& s, std::span<const BoneIndex> bones, std::size_t from, std::span<const Transform> local,
              std::span<Transform> model);
/// Blends chain bones' local rotations from `original` by weight and refreshes the subtree.
void blend_chain(const Skeleton& s, std::span<const BoneIndex> bones, std::span<const Transform> original, float weight,
                 std::span<Transform> local, std::span<Transform> model);
/// One CCD sweep (tip-side joint first) towards `target`, honouring limits (empty = none) and
/// a per-joint step cap. Keeps the chain's model transforms current.
void ccd_sweep(const Skeleton& s, std::span<const BoneIndex> bones, Vec3 target, std::span<const JointLimit> limits,
               float max_step_angle, std::span<Transform> local, std::span<Transform> model);
/// Applies limits to chain bones (relative to bind local rotations) and refreshes.
void apply_limits(const Skeleton& s, std::span<const BoneIndex> bones, std::span<const JointLimit> limits,
                  std::span<Transform> local, std::span<Transform> model);
}  // namespace detail

}  // namespace fd::ik
