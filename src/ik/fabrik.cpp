#include "fd/ik/solvers.hpp"

namespace fd::ik {

SolveResult FabrikSolver::solve(const Skeleton& s, const Chain& chain, Vec3 target, const ChainSolveParams& params,
                                std::span<Transform> local, std::span<Transform> model) {
  SolveResult r;
  const std::vector<BoneIndex>& bones = chain.bones;
  const std::size_t n = bones.size();
  const auto tip = static_cast<std::size_t>(bones.back());
  if (n < 2 || !is_finite(target)) {
    r.reachable = false;
    return r;
  }
  original_.resize(n);
  for (std::size_t j = 0; j < n; ++j) original_[j] = local[static_cast<std::size_t>(bones[j])];
  const Quat tip_rot = params.tip_rotation ? normalize(*params.tip_rotation) : model[tip].rotation;
  p_.resize(n);
  len_.resize(n - 1);

  const bool limited = params.limits.size() == n;
  const int outer_passes = limited ? 4 : 1;
  for (int pass = 0; pass < outer_passes; ++pass) {
    float total = 0.0f;
    for (std::size_t j = 0; j < n; ++j) p_[j] = model[static_cast<std::size_t>(bones[j])].translation;
    for (std::size_t j = 0; j + 1 < n; ++j) total += (len_[j] = distance(p_[j], p_[j + 1]));
    const Vec3 root = p_[0];

    if (distance(target, root) >= total) {
      r.reachable = false;
      const Vec3 dir = normalize(target - root, normalize(p_[n - 1] - root));
      for (std::size_t j = 1; j < n; ++j) p_[j] = p_[j - 1] + dir * len_[j - 1];
    } else {
      for (int it = 0; it < params.max_iterations; ++it) {
        if (distance(p_[n - 1], target) <= params.tolerance) break;
        // Backward: pin the tip to the target.
        p_[n - 1] = target;
        for (std::size_t j = n - 1; j-- > 0;) p_[j] = p_[j + 1] + normalize(p_[j] - p_[j + 1], Vec3::unit_y()) * len_[j];
        // Forward: pin the root back.
        p_[0] = root;
        for (std::size_t j = 0; j + 1 < n; ++j) p_[j + 1] = p_[j] + normalize(p_[j + 1] - p_[j], Vec3::unit_y()) * len_[j];
        ++r.iterations;
      }
    }

    // Pole: roll each interior joint about the line through its neighbours (keeps both lengths).
    if (params.pole && n >= 3) {
      for (std::size_t j = 1; j + 1 < n; ++j) {
        const Vec3 axis = p_[j + 1] - p_[j - 1];
        if (length_sq(axis) < 1e-12f) continue;
        const Vec3 ax = normalize(axis);
        const Vec3 v = p_[j] - p_[j - 1], pv = *params.pole - p_[j - 1];
        if (length_sq(reject(v, ax)) < 1e-12f || length_sq(reject(pv, ax)) < 1e-12f) continue;
        p_[j] = p_[j - 1] + rotate(from_axis_angle(ax, signed_angle(v, pv, ax)), v);
      }
    }

    // Positions -> rotations, root to tip, aiming each bone at the next solved position.
    for (std::size_t j = 0; j + 1 < n; ++j) {
      const auto bj = static_cast<std::size_t>(bones[j]);
      const Vec3 cur = model[static_cast<std::size_t>(bones[j + 1])].translation - model[bj].translation;
      const Vec3 des = p_[j + 1] - model[bj].translation;
      if (length_sq(cur) > 1e-12f && length_sq(des) > 1e-12f) {
        const Quat delta = from_to(normalize(cur), normalize(des));
        set_model_rotation(s, bones[j], normalize(delta * model[bj].rotation), local, model);
      }
      detail::chain_fk(s, bones, j + 1, local, model);
    }
    set_model_rotation(s, bones.back(), tip_rot, local, model);
    if (limited) detail::apply_limits(s, bones, params.limits, local, model);
    if (distance(model[tip].translation, target) <= params.tolerance) break;
  }
  // FABRIK moves positions without seeing rotation limits; once limits have been projected,
  // finish with limit-aware CCD sweeps from that (already close) configuration.
  if (limited) {
    for (int it = 0; it < params.max_iterations && distance(model[tip].translation, target) > params.tolerance; ++it) {
      detail::ccd_sweep(s, bones, target, params.limits, params.max_step_angle, local, model);
      ++r.iterations;
    }
  }

  detail::blend_chain(s, bones, original_, params.weight, local, model);
  r.error = distance(model[tip].translation, target);
  r.converged = r.error <= params.tolerance;
  return r;
}

}  // namespace fd::ik
