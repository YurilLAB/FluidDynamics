#include "fd/ik/solvers.hpp"

namespace fd::ik {

namespace detail {
void ccd_sweep(const Skeleton& s, std::span<const BoneIndex> bones, Vec3 target, std::span<const JointLimit> limits,
               float max_step_angle, std::span<Transform> local, std::span<Transform> model) {
  const std::size_t n = bones.size();
  const auto tip = static_cast<std::size_t>(bones[n - 1]);
  const bool limited = limits.size() == n;
  for (std::size_t j = n - 1; j-- > 0;) {
    const auto bj = static_cast<std::size_t>(bones[j]);
    const Vec3 pj = model[bj].translation;
    const Vec3 v1 = model[tip].translation - pj, v2 = target - pj;
    if (length_sq(v1) < 1e-12f || length_sq(v2) < 1e-12f) continue;
    Quat delta = from_to(normalize(v1), normalize(v2));
    if (max_step_angle < kPi) {
      const float a = angle(delta);
      if (a > max_step_angle) delta = pow(delta, max_step_angle / a);
    }
    set_model_rotation(s, bones[j], normalize(delta * model[bj].rotation), local, model);
    if (limited) local[bj].rotation = limits[j].apply(local[bj].rotation, s.bind_local()[bj].rotation);
    chain_fk(s, bones, j, local, model);
  }
}
}  // namespace detail

SolveResult CcdSolver::solve(const Skeleton& s, const Chain& chain, Vec3 target, const ChainSolveParams& params,
                             std::span<Transform> local, std::span<Transform> model) {
  SolveResult r;
  const std::vector<BoneIndex>& bones = chain.bones;
  const std::size_t n = bones.size();
  if (n < 2 || !is_finite(target)) {
    r.reachable = false;
    return r;
  }
  const auto tip = static_cast<std::size_t>(bones.back());
  original_.resize(n);
  for (std::size_t j = 0; j < n; ++j) original_[j] = local[static_cast<std::size_t>(bones[j])];
  const Quat tip_rot = params.tip_rotation ? normalize(*params.tip_rotation) : model[tip].rotation;
  const bool limited = params.limits.size() == n;
  r.reachable = distance(target, model[static_cast<std::size_t>(bones[0])].translation) <= chain.length(model);

  for (int it = 0; it < params.max_iterations; ++it) {
    if (distance(model[tip].translation, target) <= params.tolerance) break;
    detail::ccd_sweep(s, bones, target, limited ? params.limits : std::span<const JointLimit>{}, params.max_step_angle,
                      local, model);
    ++r.iterations;
  }
  set_model_rotation(s, bones.back(), tip_rot, local, model);
  if (limited) {
    local[tip].rotation = params.limits[n - 1].apply(local[tip].rotation, s.bind_local()[tip].rotation);
  }
  detail::blend_chain(s, bones, original_, params.weight, local, model);
  r.error = distance(model[tip].translation, target);
  r.converged = r.error <= params.tolerance;
  return r;
}

}  // namespace fd::ik
