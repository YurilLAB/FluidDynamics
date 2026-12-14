#include "fd/core/math.hpp"

namespace fd {

float wrap_angle(float radians) {
  float r = std::fmod(radians + kPi, kTwoPi);
  if (r <= 0.0f) r += kTwoPi;
  return r - kPi;
}

Vec3 normalize(Vec3 v, Vec3 fallback) {
  const float len_sq = length_sq(v);
  if (!(len_sq > 1e-12f) || !std::isfinite(len_sq)) return fallback;
  return v / std::sqrt(len_sq);
}

Vec3 any_orthogonal(Vec3 v) {
  const Vec3 helper = std::fabs(v.x) < 0.9f ? Vec3::unit_x() : Vec3::unit_y();
  return normalize(cross(v, helper), Vec3::unit_z());
}

float signed_angle(Vec3 a, Vec3 b, Vec3 n) {
  const Vec3 pa = reject(a, n);
  const Vec3 pb = reject(b, n);
  return std::atan2(dot(cross(pa, pb), n), dot(pa, pb));
}

bool near_equal(Vec3 a, Vec3 b, float tolerance) {
  return std::fabs(a.x - b.x) <= tolerance && std::fabs(a.y - b.y) <= tolerance &&
         std::fabs(a.z - b.z) <= tolerance;
}

// ---------------------------------------------------------------------------------------------
Quat normalize(Quat q) {
  const float len_sq = dot(q, q);
  if (!(len_sq > 1e-20f) || !std::isfinite(len_sq)) return Quat::identity();
  const float inv = 1.0f / std::sqrt(len_sq);
  return {q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}

Quat from_axis_angle(Vec3 unit_axis, float radians) {
  const float half = 0.5f * radians;
  const float s = std::sin(half);
  return {unit_axis.x * s, unit_axis.y * s, unit_axis.z * s, std::cos(half)};
}

float angle(Quat q) { return 2.0f * std::atan2(length(q.xyz()), std::fabs(q.w)); }

void to_axis_angle(Quat q, Vec3& unit_axis, float& radians) {
  if (q.w < 0.0f) q = negate(q);
  const float s = length(q.xyz());
  radians = 2.0f * std::atan2(s, q.w);
  unit_axis = s > 1e-9f ? q.xyz() / s : Vec3::unit_x();
}

Quat from_to(Vec3 from, Vec3 to) {
  const float d = dot(from, to);
  if (d < -1.0f + 1e-6f) return from_axis_angle(any_orthogonal(from), kPi);
  const Vec3 c = cross(from, to);
  return normalize(Quat{c.x, c.y, c.z, 1.0f + d});
}

Quat from_basis(Vec3 xa, Vec3 ya, Vec3 za) {
  const float m00 = xa.x, m01 = ya.x, m02 = za.x;
  const float m10 = xa.y, m11 = ya.y, m12 = za.y;
  const float m20 = xa.z, m21 = ya.z, m22 = za.z;
  const float trace = m00 + m11 + m22;
  Quat q;
  if (trace > 0.0f) {
    const float s = std::sqrt(trace + 1.0f) * 2.0f;
    q = {(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25f * s};
  } else if (m00 > m11 && m00 > m22) {
    const float s = std::sqrt(1.0f + m00 - m11 - m22) * 2.0f;
    q = {0.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s};
  } else if (m11 > m22) {
    const float s = std::sqrt(1.0f + m11 - m00 - m22) * 2.0f;
    q = {(m01 + m10) / s, 0.25f * s, (m12 + m21) / s, (m02 - m20) / s};
  } else {
    const float s = std::sqrt(1.0f + m22 - m00 - m11) * 2.0f;
    q = {(m02 + m20) / s, (m12 + m21) / s, 0.25f * s, (m10 - m01) / s};
  }
  return normalize(q);
}

Quat look_rotation(Vec3 forward, Vec3 up) {
  const Vec3 z = normalize(forward, Vec3::unit_z());
  Vec3 x = cross(up, z);
  x = length_sq(x) > 1e-10f ? normalize(x) : any_orthogonal(z);
  const Vec3 y = cross(z, x);
  return from_basis(x, y, z);
}

Quat nlerp(Quat a, Quat b, float t) {
  b = align_hemisphere(b, a);
  return normalize(Quat{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t,
                        a.w + (b.w - a.w) * t});
}

Quat slerp(Quat a, Quat b, float t) {
  float d = dot(a, b);
  if (d < 0.0f) {
    b = negate(b);
    d = -d;
  }
  if (d > 0.9995f) return nlerp(a, b, t);
  const float theta = std::acos(d);
  const float inv_sin = 1.0f / std::sin(theta);
  const float wa = std::sin((1.0f - t) * theta) * inv_sin;
  const float wb = std::sin(t * theta) * inv_sin;
  return normalize(Quat{a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb, a.w * wa + b.w * wb});
}

void swing_twist(Quat q, Vec3 twist_axis, Quat& swing, Quat& twist) {
  const Vec3 p = twist_axis * dot(q.xyz(), twist_axis);
  const Quat raw{p.x, p.y, p.z, q.w};
  if (dot(raw, raw) < 1e-12f) {
    // 180 degree swing: the twist is undefined, choose identity.
    twist = Quat::identity();
  } else {
    twist = normalize(raw);
  }
  swing = q * conjugate(twist);
}

Vec3 to_scaled_axis(Quat q) {
  if (q.w < 0.0f) q = negate(q);
  const Vec3 v = q.xyz();
  const float s = length(v);
  if (s < 1e-8f) return v * 2.0f;
  return v * (2.0f * std::atan2(s, q.w) / s);
}

Quat from_scaled_axis(Vec3 v) {
  const float a = length(v);
  if (a < 1e-8f) return normalize(Quat{v.x * 0.5f, v.y * 0.5f, v.z * 0.5f, 1.0f});
  return from_axis_angle(v / a, a);
}

Quat pow(Quat q, float t) { return from_scaled_axis(to_scaled_axis(q) * t); }

bool near_equal(Quat a, Quat b, float tolerance) {
  return std::fabs(std::fabs(dot(a, b)) - 1.0f) <= tolerance;
}

// ---------------------------------------------------------------------------------------------
Vec3 inverse_transform_point(const Transform& t, Vec3 p) {
  return rotate(conjugate(t.rotation), p - t.translation) / t.scale;
}

Vec3 inverse_transform_vector(const Transform& t, Vec3 v) {
  return rotate(conjugate(t.rotation), v) / t.scale;
}

Transform inverse(const Transform& t) {
  const Quat inv_r = conjugate(t.rotation);
  const Vec3 inv_s{1.0f / t.scale.x, 1.0f / t.scale.y, 1.0f / t.scale.z};
  return {inv_r, -(inv_s * rotate(inv_r, t.translation)), inv_s};
}

Transform to_local(const Transform& parent, const Transform& world) {
  const Quat inv_r = conjugate(parent.rotation);
  return {normalize(inv_r * world.rotation), rotate(inv_r, world.translation - parent.translation) / parent.scale,
          world.scale / parent.scale};
}

Transform blend(const Transform& a, const Transform& b, float t) {
  return {nlerp(a.rotation, b.rotation, t), lerp(a.translation, b.translation, t), lerp(a.scale, b.scale, t)};
}

bool is_finite(const Transform& t) {
  return is_finite(t.rotation) && is_finite(t.translation) && is_finite(t.scale);
}

bool near_equal(const Transform& a, const Transform& b, float tolerance) {
  return near_equal(a.rotation, b.rotation, tolerance) && near_equal(a.translation, b.translation, tolerance) &&
         near_equal(a.scale, b.scale, tolerance);
}

// ---------------------------------------------------------------------------------------------
Mat4 operator*(const Mat4& a, const Mat4& b) {
  Mat4 r;
  for (int c = 0; c < 4; ++c) {
    for (int row = 0; row < 4; ++row) {
      float s = 0.0f;
      for (int k = 0; k < 4; ++k) s += a.m[k][row] * b.m[c][k];
      r.m[c][row] = s;
    }
  }
  return r;
}

Mat4 to_matrix(const Transform& t) {
  const Vec3 cx = rotate(t.rotation, Vec3::unit_x()) * t.scale.x;
  const Vec3 cy = rotate(t.rotation, Vec3::unit_y()) * t.scale.y;
  const Vec3 cz = rotate(t.rotation, Vec3::unit_z()) * t.scale.z;
  Mat4 r;
  r.m[0][0] = cx.x; r.m[0][1] = cx.y; r.m[0][2] = cx.z; r.m[0][3] = 0.0f;
  r.m[1][0] = cy.x; r.m[1][1] = cy.y; r.m[1][2] = cy.z; r.m[1][3] = 0.0f;
  r.m[2][0] = cz.x; r.m[2][1] = cz.y; r.m[2][2] = cz.z; r.m[2][3] = 0.0f;
  r.m[3][0] = t.translation.x; r.m[3][1] = t.translation.y; r.m[3][2] = t.translation.z; r.m[3][3] = 1.0f;
  return r;
}

Transform to_transform(const Mat4& m) {
  Vec3 cx{m.m[0][0], m.m[0][1], m.m[0][2]};
  const Vec3 cy{m.m[1][0], m.m[1][1], m.m[1][2]};
  const Vec3 cz{m.m[2][0], m.m[2][1], m.m[2][2]};
  Transform t;
  t.translation = {m.m[3][0], m.m[3][1], m.m[3][2]};
  t.scale = {length(cx), length(cy), length(cz)};
  if (dot(cross(cx, cy), cz) < 0.0f) {
    t.scale.x = -t.scale.x;
    cx = -cx;
  }
  const float sx = std::fabs(t.scale.x), sy = t.scale.y, sz = t.scale.z;
  if (sx < kEpsilon || sy < kEpsilon || sz < kEpsilon) {
    t.rotation = Quat::identity();
  } else {
    t.rotation = from_basis(cx / sx, cy / sy, cz / sz);
  }
  return t;
}

Vec3 transform_point(const Mat4& m, Vec3 p) {
  return {m.m[0][0] * p.x + m.m[1][0] * p.y + m.m[2][0] * p.z + m.m[3][0],
          m.m[0][1] * p.x + m.m[1][1] * p.y + m.m[2][1] * p.z + m.m[3][1],
          m.m[0][2] * p.x + m.m[1][2] * p.y + m.m[2][2] * p.z + m.m[3][2]};
}

Mat4 perspective(float fov_y, float aspect, float z_near, float z_far) {
  const float f = 1.0f / std::tan(0.5f * fov_y);
  Mat4 r;
  r.m[0][0] = f / aspect;
  r.m[1][1] = f;
  r.m[2][2] = (z_far + z_near) / (z_near - z_far);
  r.m[2][3] = -1.0f;
  r.m[3][2] = 2.0f * z_far * z_near / (z_near - z_far);
  r.m[3][3] = 0.0f;
  return r;
}

Mat4 look_at(Vec3 eye, Vec3 target, Vec3 up) {
  const Vec3 f = normalize(target - eye, -Vec3::unit_z());
  const Vec3 s = normalize(cross(f, up), Vec3::unit_x());
  const Vec3 u = cross(s, f);
  Mat4 r;
  r.m[0][0] = s.x; r.m[1][0] = s.y; r.m[2][0] = s.z;
  r.m[0][1] = u.x; r.m[1][1] = u.y; r.m[2][1] = u.z;
  r.m[0][2] = -f.x; r.m[1][2] = -f.y; r.m[2][2] = -f.z;
  r.m[3][0] = -dot(s, eye);
  r.m[3][1] = -dot(u, eye);
  r.m[3][2] = dot(f, eye);
  return r;
}

}  // namespace fd
