#include "fd/ik/solvers.hpp"

namespace fd::ik {

SolveResult solve_two_bone(const Skeleton& s, BoneIndex a, BoneIndex b, BoneIndex c, Vec3 target,
                           const TwoBoneParams& params, std::span<Transform> local, std::span<Transform> model) {
  SolveResult r;
  const auto ia = static_cast<std::size_t>(a), ib = static_cast<std::size_t>(b), ic = static_cast<std::size_t>(c);
  if (a == b || b == c || !s.is_ancestor_or_self(a, b) || !s.is_ancestor_or_self(b, c) || !is_finite(target)) {
    r.reachable = false;
    r.error = is_finite(target) ? distance(model[ic].translation, target) : 0.0f;
    return r;
  }
  const Vec3 pa = model[ia].translation, pb = model[ib].translation, pc = model[ic].translation;
  const float lab = distance(pa, pb), lcb = distance(pb, pc);
  if (lab < 1e-6f || lcb < 1e-6f) {
    r.reachable = false;
    r.error = distance(pc, target);
    return r;
  }
  const Transform orig_a = local[ia], orig_b = local[ib], orig_c = local[ic];
  const Quat b_model_orig = model[ib].rotation;
  const Quat tip_rot = params.tip_rotation ? normalize(*params.tip_rotation) : model[ic].rotation;

  const float reach = lab + lcb;
  const float min_reach = std::fabs(lab - lcb);
  const Vec3 to_t = target - pa;
  const float dist_raw = length(to_t);
  r.reachable = dist_raw <= reach && dist_raw >= min_reach;

  // Soft reach: approach full extension asymptotically instead of snapping straight.
  float d = dist_raw;
  if (params.softness > 0.0f) {
    const float da = reach * (1.0f - saturate(params.softness));
    const float soft = reach - da;
    if (d > da && soft > 1e-6f) d = da + soft * (1.0f - std::exp(-(d - da) / soft));
  }
  d = clamp(d, min_reach + 1e-5f * reach, reach * (1.0f - 1e-6f));

  const Vec3 ac = pc - pa, ab = pb - pa;
  const Vec3 dir_t = normalize(to_t, normalize(ac, Vec3::unit_y()));

  // Bend plane normal: from the current pose unless the limb is (nearly) straight.
  Vec3 axis0 = cross(ac, ab);
  if (length(axis0) < 1e-4f * length(ac) * lab) {
    Vec3 hint = ab;
    if (params.pole) {
      hint = *params.pole - pa;
    } else if (length_sq(params.bend_hint) > 0.0f) {
      hint = params.bend_hint;
    }
    axis0 = cross(ac, hint);
    if (length(axis0) < 1e-6f) axis0 = any_orthogonal(normalize(ac, dir_t));
  }
  axis0 = normalize(axis0);

  const float ac_ab_0 = safe_acos(dot(normalize(ac, dir_t), normalize(ab, dir_t)));
  const float ba_bc_0 = safe_acos(dot(normalize(pa - pb), normalize(pc - pb)));
  const float ac_ab_1 = safe_acos((lcb * lcb - lab * lab - d * d) / (-2.0f * lab * d));
  const float ba_bc_1 = safe_acos((d * d - lab * lab - lcb * lcb) / (-2.0f * lab * lcb));

  // r1 bends the middle joint, r0 swings the limb so the tip returns to the original a->c line,
  // r2 turns that line onto the target, r3 rolls the bend plane towards the pole.
  const Quat r0 = from_axis_angle(axis0, ac_ab_1 - ac_ab_0);
  const Quat r1 = from_axis_angle(axis0, ba_bc_1 - ba_bc_0);
  const Quat r2 = from_to(normalize(ac, dir_t), dir_t);
  Quat ra = r2 * r0;
  Quat rb = r2 * r0 * r1;
  if (params.pole) {
    const Vec3 b_new = pa + rotate(ra, ab);
    const Vec3 v = reject(b_new - pa, dir_t), pv = reject(*params.pole - pa, dir_t);
    if (length_sq(v) > 1e-10f && length_sq(pv) > 1e-10f) {
      const Quat r3 = from_axis_angle(dir_t, signed_angle(v, pv, dir_t));
      ra = r3 * ra;
      rb = r3 * rb;
    }
  }

  set_model_rotation(s, a, normalize(ra * model[ia].rotation), local, model);
  update_model_from(s, a, local, model);
  set_model_rotation(s, b, normalize(rb * b_model_orig), local, model);
  update_model_from(s, b, local, model);
  set_model_rotation(s, c, tip_rot, local, model);

  if (params.weight < 1.0f) {
    const float w = saturate(params.weight);
    local[ia].rotation = nlerp(orig_a.rotation, local[ia].rotation, w);
    local[ib].rotation = nlerp(orig_b.rotation, local[ib].rotation, w);
    local[ic].rotation = nlerp(orig_c.rotation, local[ic].rotation, w);
  }
  update_model_from(s, a, local, model);

  r.iterations = 1;
  r.error = distance(model[ic].translation, target);
  r.converged = r.error <= 1e-3f;
  return r;
}

}  // namespace fd::ik
