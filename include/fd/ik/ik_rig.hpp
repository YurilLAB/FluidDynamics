#pragma once
// IKRig: any number of IK goals on one character, run as a single PoseModifier.
//
// Goals are solved in priority order. Goals whose chains share bones (e.g. two hands that both
// bend the spine) can be iterated `passes` times so they settle against each other instead of
// the last goal simply winning.

#include <string>
#include <vector>

#include "fd/ik/solvers.hpp"
#include "fd/skeleton/modifier.hpp"

namespace fd::ik {

enum class SolverType { TwoBone, Fabrik, Ccd };
enum class Space { Model, World };

struct Goal {
  std::string name;
  SolverType solver = SolverType::TwoBone;
  Chain chain;  // TwoBone uses chain.bones[0], the middle bone and the tip (needs >= 3 bones)
  Space space = Space::World;
  Vec3 target;
  std::optional<Vec3> pole;          // same space as target
  std::optional<Quat> tip_rotation;  // same space as target
  float weight = 1.0f;
  int priority = 0;
  bool enabled = true;
  // Solver tuning.
  int max_iterations = 20;
  float tolerance = 1e-3f;
  float softness = 0.0f;             // two-bone only
  Vec3 bend_hint = Vec3::zero();     // two-bone only, model space
  float max_step_angle = kPi;        // CCD only
  std::vector<JointLimit> limits;    // FABRIK/CCD: empty or one per chain bone (other sizes are ignored)

  SolveResult last_result;           // written by IKRig::apply
};

class IKRig final : public PoseModifier {
 public:
  /// Validates the goal against `skeleton` (chain shape, limit count) and adds it.
  Result<int> add_goal(const Skeleton& skeleton, Goal goal);
  int find(std::string_view name) const;
  Goal& goal(int i) { return goals_[static_cast<std::size_t>(i)]; }
  const Goal& goal(int i) const { return goals_[static_cast<std::size_t>(i)]; }
  std::size_t size() const { return goals_.size(); }

  int passes = 1;

  std::string_view name() const override { return "ik_rig"; }
  void apply(PoseContext& ctx) override;

 private:
  std::vector<Goal> goals_;
  std::vector<std::size_t> order_;
  FabrikSolver fabrik_;
  CcdSolver ccd_;
};

}  // namespace fd::ik
