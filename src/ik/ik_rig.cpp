#include "fd/ik/ik_rig.hpp"

#include <algorithm>
#include <numeric>

#include "fd/core/algorithm.hpp"

namespace fd::ik {

Result<int> IKRig::add_goal(const Skeleton& skeleton, Goal goal) {
  if (goal.chain.bones.size() < 2) return {Errc::invalid_argument, "goal '" + goal.name + "': chain too short"};
  for (BoneIndex b : goal.chain.bones) {
    if (!skeleton.valid_index(b)) return {Errc::out_of_range, "goal '" + goal.name + "': bone index"};
  }
  for (std::size_t j = 1; j < goal.chain.bones.size(); ++j) {
    if (!skeleton.is_ancestor_or_self(goal.chain.bones[j - 1], goal.chain.bones[j])) {
      return {Errc::bad_hierarchy, "goal '" + goal.name + "': chain bones are not an ancestor path"};
    }
  }
  if (goal.solver == SolverType::TwoBone && goal.chain.bones.size() < 3) {
    return {Errc::invalid_argument, "goal '" + goal.name + "': two-bone IK needs root, middle and tip"};
  }
  if (!goal.limits.empty() && goal.limits.size() != goal.chain.bones.size()) {
    return {Errc::size_mismatch, "goal '" + goal.name + "': limits must match chain length"};
  }
  if (find(goal.name) >= 0) return {Errc::already_exists, "goal '" + goal.name + "' exists"};
  goals_.push_back(std::move(goal));
  return static_cast<int>(goals_.size()) - 1;
}

int IKRig::find(std::string_view n) const {
  for (std::size_t i = 0; i < goals_.size(); ++i) {
    if (goals_[i].name == n) return static_cast<int>(i);
  }
  return -1;
}

void IKRig::apply(PoseContext& ctx) {
  const Skeleton& s = *ctx.skeleton;
  order_.resize(goals_.size());
  std::iota(order_.begin(), order_.end(), std::size_t{0});
  insertion_sort(order_.begin(), order_.end(),
                 [this](std::size_t a, std::size_t b) { return goals_[a].priority < goals_[b].priority; });

  for (int pass = 0; pass < std::max(passes, 1); ++pass) {
    for (std::size_t gi : order_) {
      Goal& g = goals_[gi];
      if (!g.enabled || g.weight <= 0.0f) continue;
      const bool world = g.space == Space::World;
      const Vec3 target = world ? ctx.world_to_model(g.target) : g.target;
      std::optional<Vec3> pole;
      if (g.pole) pole = world ? ctx.world_to_model(*g.pole) : *g.pole;
      std::optional<Quat> tip;
      if (g.tip_rotation) tip = world ? normalize(conjugate(ctx.world.rotation) * *g.tip_rotation) : *g.tip_rotation;

      if (g.solver == SolverType::TwoBone) {
        const auto& b = g.chain.bones;
        TwoBoneParams p;
        p.weight = g.weight;
        p.softness = g.softness;
        p.pole = pole;
        p.bend_hint = g.bend_hint;
        p.tip_rotation = tip;
        g.last_result = solve_two_bone(s, b.front(), b[b.size() - 2], b.back(), target, p, ctx.local, ctx.model);
      } else {
        ChainSolveParams p;
        p.max_iterations = g.max_iterations;
        p.tolerance = g.tolerance;
        p.weight = g.weight;
        p.pole = pole;
        p.tip_rotation = tip;
        p.limits = g.limits;
        p.max_step_angle = g.max_step_angle;
        g.last_result = g.solver == SolverType::Fabrik ? fabrik_.solve(s, g.chain, target, p, ctx.local, ctx.model)
                                                       : ccd_.solve(s, g.chain, target, p, ctx.local, ctx.model);
      }
    }
  }
}

}  // namespace fd::ik
