#pragma once
// IK solvers. All take a model-space target and edit `local` and `model` in place.
//
//   * Two-bone: analytic (law of cosines). Exact, branch-free per frame, supports pole vectors,
//     soft reach (no knee pop at full extension) and a fallback bend direction for straight
//     limbs. Use for arms and legs.
//   * FABRIK (Aristidou & Lasenby 2011): positional, fast convergence on long chains, poles via
//     per-joint plane rotation. Use for spines, tails, tentacles, multi-segment creature legs.
//   * CCD: rotational, works directly with rotation limits and per-step damping. Use for
//     fingers, necks and chains that need hard joint limits.

#include "fd/ik/chain.hpp"

namespace fd::ik {

struct TwoBoneParams {
  float weight = 1.0f;
  /// Fraction of the full reach over which the limb eases into full extension (0 = hard).
  float softness = 0.0f;
  /// Model-space point the middle joint (elbow, knee) should point towards.
  std::optional<Vec3> pole;
  /// Model-space direction used as the bend direction when the limb is straight and no pole is
  /// given (e.g. +Z for knees). Zero = derive from the input pose, then any perpendicular.
  Vec3 bend_hint = Vec3::zero();
  std::optional<Quat> tip_rotation;  // model space; otherwise the tip keeps its input rotation
};

/// a -> b -> c must be ancestors in that order (twist bones in between are allowed).
SolveResult solve_two_bone(const Skeleton& skeleton, BoneIndex a, BoneIndex b, BoneIndex c, Vec3 target,
                           const TwoBoneParams& params, std::span<Transform> local, std::span<Transform> model);

/// FABRIK with optional pole. With joint limits, each outer pass projects rotations onto the
/// limits, and limit-aware CCD sweeps finish the solve (FABRIK alone cannot see rotation limits).
class FabrikSolver {
 public:
  SolveResult solve(const Skeleton& skeleton, const Chain& chain, Vec3 target, const ChainSolveParams& params,
                    std::span<Transform> local, std::span<Transform> model);

 private:
  std::vector<Vec3> p_;
  std::vector<float> len_;
  std::vector<Transform> original_;
};

/// Cyclic coordinate descent with per-joint limits and damping.
class CcdSolver {
 public:
  SolveResult solve(const Skeleton& skeleton, const Chain& chain, Vec3 target, const ChainSolveParams& params,
                    std::span<Transform> local, std::span<Transform> model);

 private:
  std::vector<Transform> original_;
};

}  // namespace fd::ik
