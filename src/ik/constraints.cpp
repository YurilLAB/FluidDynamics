#include "fd/ik/chain.hpp"

namespace fd::ik {

namespace {
float signed_twist_angle(Quat twist, Vec3 axis) {
  return wrap_angle(2.0f * std::atan2(dot(twist.xyz(), axis), twist.w));
}
}  // namespace

JointLimit JointLimit::hinge(Vec3 axis, float min_angle, float max_angle) {
  JointLimit l;
  l.type = Type::Hinge;
  l.axis = normalize(axis, Vec3::unit_x());
  l.min_angle = min_angle;
  l.max_angle = max_angle;
  return l;
}

JointLimit JointLimit::cone(Vec3 twist_axis, float swing_limit, float twist_min, float twist_max) {
  JointLimit l;
  l.type = Type::Cone;
  l.axis = normalize(twist_axis, Vec3::unit_y());
  l.swing_limit = swing_limit;
  l.twist_min = twist_min;
  l.twist_max = twist_max;
  return l;
}

Quat JointLimit::apply(Quat local_rotation, Quat reference) const {
  if (type == Type::None) return local_rotation;
  const Quat rel = normalize(conjugate(reference) * local_rotation);
  Quat swing, twist;
  swing_twist(rel, axis, swing, twist);
  if (type == Type::Hinge) {
    const float a = clamp(signed_twist_angle(twist, axis), min_angle, max_angle);
    return normalize(reference * from_axis_angle(axis, a));
  }
  const float sa = angle(swing);
  if (sa > swing_limit && sa > 0.0f) swing = pow(swing, swing_limit / sa);
  const float ta = signed_twist_angle(twist, axis);
  const float tc = clamp(ta, twist_min, twist_max);
  if (tc != ta) twist = from_axis_angle(axis, tc);
  return normalize(reference * swing * twist);
}

bool JointLimit::satisfied(Quat local_rotation, Quat reference, float tolerance) const {
  return angle(conjugate(apply(local_rotation, reference)) * local_rotation) <= tolerance;
}

}  // namespace fd::ik
