#pragma once
// Core maths for FluidDynamics.
//
// Conventions (see docs/ARCHITECTURE.md):
//   * Right-handed, +Y up, characters face +Z, units are metres and radians.
//   * Quaternions are unit quaternions stored (x, y, z, w); q * v rotates v by q.
//   * Transform composition `parent * child` gives the child in the parent's space,
//     with rotation and scale composed independently (no shear), like most engines.
//   * Mat4 is column-major and only used at the boundary (rendering, file import).

#include <cmath>
#include <cstdint>

namespace fd {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kTwoPi = 2.0f * kPi;
inline constexpr float kHalfPi = 0.5f * kPi;
inline constexpr float kEpsilon = 1e-6f;

constexpr float deg_to_rad(float deg) { return deg * (kPi / 180.0f); }
constexpr float rad_to_deg(float rad) { return rad * (180.0f / kPi); }
constexpr float clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
constexpr float saturate(float v) { return clamp(v, 0.0f, 1.0f); }
constexpr float lerp(float a, float b, float t) { return a + (b - a) * t; }
constexpr float smoothstep(float t) { t = saturate(t); return t * t * (3.0f - 2.0f * t); }
inline bool is_finite(float v) { return std::isfinite(v); }
inline float safe_acos(float v) { return std::acos(clamp(v, -1.0f, 1.0f)); }
/// Wraps an angle to (-pi, pi].
float wrap_angle(float radians);

// ---------------------------------------------------------------------------------------------
struct Vec3 {
  float x = 0.0f, y = 0.0f, z = 0.0f;

  constexpr Vec3() = default;
  constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
  constexpr explicit Vec3(float s) : x(s), y(s), z(s) {}

  static constexpr Vec3 zero() { return {}; }
  static constexpr Vec3 one() { return {1.0f, 1.0f, 1.0f}; }
  static constexpr Vec3 unit_x() { return {1.0f, 0.0f, 0.0f}; }
  static constexpr Vec3 unit_y() { return {0.0f, 1.0f, 0.0f}; }
  static constexpr Vec3 unit_z() { return {0.0f, 0.0f, 1.0f}; }

  constexpr float operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
  constexpr Vec3& operator+=(Vec3 o) { x += o.x; y += o.y; z += o.z; return *this; }
  constexpr Vec3& operator-=(Vec3 o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
  constexpr Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
  constexpr Vec3& operator/=(float s) { x /= s; y /= s; z /= s; return *this; }
};

constexpr Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
constexpr Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
constexpr Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
constexpr Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
constexpr Vec3 operator*(float s, Vec3 a) { return {a.x * s, a.y * s, a.z * s}; }
constexpr Vec3 operator/(Vec3 a, float s) { return {a.x / s, a.y / s, a.z / s}; }
/// Component-wise product (used for non-uniform scale).
constexpr Vec3 operator*(Vec3 a, Vec3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
constexpr Vec3 operator/(Vec3 a, Vec3 b) { return {a.x / b.x, a.y / b.y, a.z / b.z}; }
constexpr bool operator==(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

constexpr float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
constexpr float length_sq(Vec3 a) { return dot(a, a); }
inline float length(Vec3 a) { return std::sqrt(dot(a, a)); }
inline float distance(Vec3 a, Vec3 b) { return length(a - b); }
constexpr Vec3 lerp(Vec3 a, Vec3 b, float t) { return a + (b - a) * t; }
constexpr Vec3 min(Vec3 a, Vec3 b) { return {a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z}; }
constexpr Vec3 max(Vec3 a, Vec3 b) { return {a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z}; }
inline bool is_finite(Vec3 v) { return is_finite(v.x) && is_finite(v.y) && is_finite(v.z); }
/// Unit vector in the direction of v, or `fallback` when v is (nearly) zero.
Vec3 normalize(Vec3 v, Vec3 fallback = Vec3::unit_y());
/// v with its component along unit axis n removed.
constexpr Vec3 reject(Vec3 v, Vec3 n) { return v - n * dot(v, n); }
/// Any unit vector perpendicular to unit vector v.
Vec3 any_orthogonal(Vec3 v);
/// Signed angle from a to b around unit axis n (both projected onto the plane of n).
float signed_angle(Vec3 a, Vec3 b, Vec3 n);
bool near_equal(Vec3 a, Vec3 b, float tolerance = 1e-5f);

// ---------------------------------------------------------------------------------------------
struct Quat {
  float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;

  constexpr Quat() = default;
  constexpr Quat(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}
  static constexpr Quat identity() { return {}; }
  constexpr Vec3 xyz() const { return {x, y, z}; }
};

/// Hamilton product: (a * b) applies b first, then a.
constexpr Quat operator*(Quat a, Quat b) {
  return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
          a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
constexpr bool operator==(Quat a, Quat b) { return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w; }
constexpr float dot(Quat a, Quat b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }
constexpr Quat conjugate(Quat q) { return {-q.x, -q.y, -q.z, q.w}; }
constexpr Quat negate(Quat q) { return {-q.x, -q.y, -q.z, -q.w}; }
/// Rotates v by unit quaternion q.
constexpr Vec3 rotate(Quat q, Vec3 v) {
  const Vec3 u = q.xyz();
  const Vec3 t = cross(u, v) * 2.0f;
  return v + t * q.w + cross(u, t);
}
constexpr Vec3 operator*(Quat q, Vec3 v) { return rotate(q, v); }
inline bool is_finite(Quat q) { return is_finite(q.x) && is_finite(q.y) && is_finite(q.z) && is_finite(q.w); }

Quat normalize(Quat q);
Quat from_axis_angle(Vec3 unit_axis, float radians);
/// Rotation angle in [0, pi] (shortest arc).
float angle(Quat q);
void to_axis_angle(Quat q, Vec3& unit_axis, float& radians);
/// Shortest rotation taking unit vector `from` onto unit vector `to` (handles opposite vectors).
Quat from_to(Vec3 from, Vec3 to);
/// Rotation whose +Z axis is `forward` and whose +Y axis is as close as possible to `up`.
Quat look_rotation(Vec3 forward, Vec3 up = Vec3::unit_y());
/// Rotation from an orthonormal basis (columns are the rotated X, Y, Z axes).
Quat from_basis(Vec3 x_axis, Vec3 y_axis, Vec3 z_axis);
/// Normalised linear interpolation on the shortest path. Cheap and torque-minimal for blending.
Quat nlerp(Quat a, Quat b, float t);
/// Spherical interpolation on the shortest path (constant angular velocity).
Quat slerp(Quat a, Quat b, float t);
/// Returns q or -q, whichever lies in the same hemisphere as `reference`.
constexpr Quat align_hemisphere(Quat q, Quat reference) { return dot(q, reference) < 0.0f ? negate(q) : q; }
/// Splits q = swing * twist, where twist rotates about unit `twist_axis`.
void swing_twist(Quat q, Vec3 twist_axis, Quat& swing, Quat& twist);
/// Scaled-angle-axis (rotation vector) conversions used by springs.
Vec3 to_scaled_axis(Quat q);
Quat from_scaled_axis(Vec3 v);
/// Raises a rotation to a power (scales its angle), shortest path.
Quat pow(Quat q, float t);
bool near_equal(Quat a, Quat b, float tolerance = 1e-5f);  // treats q and -q as equal

// ---------------------------------------------------------------------------------------------
struct Transform {
  Quat rotation{};
  Vec3 translation{};
  Vec3 scale{1.0f, 1.0f, 1.0f};

  static constexpr Transform identity() { return {}; }
  static constexpr Transform from_translation(Vec3 t) { return {Quat{}, t, Vec3::one()}; }
  static constexpr Transform from_rotation(Quat r) { return {r, Vec3{}, Vec3::one()}; }
};

/// parent * child: expresses child (given in parent space) in the parent's parent space.
constexpr Transform operator*(const Transform& parent, const Transform& child) {
  return {parent.rotation * child.rotation,
          parent.translation + rotate(parent.rotation, parent.scale * child.translation),
          parent.scale * child.scale};
}
constexpr Vec3 transform_point(const Transform& t, Vec3 p) { return t.translation + rotate(t.rotation, t.scale * p); }
constexpr Vec3 transform_vector(const Transform& t, Vec3 v) { return rotate(t.rotation, t.scale * v); }
Vec3 inverse_transform_point(const Transform& t, Vec3 p);
Vec3 inverse_transform_vector(const Transform& t, Vec3 v);
/// Inverse transform. Exact when scale is uniform; with non-uniform scale `t * inverse(t)` is
/// still the identity but `inverse(t) * t` is not (shear cannot be represented).
Transform inverse(const Transform& t);
/// Child-in-parent-space from two transforms in the same space. Exact for any positive scale.
Transform to_local(const Transform& parent, const Transform& world);
/// Interpolates translation and scale linearly and rotation with nlerp.
Transform blend(const Transform& a, const Transform& b, float t);
bool is_finite(const Transform& t);
bool near_equal(const Transform& a, const Transform& b, float tolerance = 1e-5f);

// ---------------------------------------------------------------------------------------------
/// Column-major 4x4 matrix: m[column][row]. Used at boundaries only.
struct Mat4 {
  float m[4][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
  static Mat4 identity() { return {}; }
  const float* data() const { return &m[0][0]; }
};
Mat4 operator*(const Mat4& a, const Mat4& b);
Mat4 to_matrix(const Transform& t);
/// Decomposes an affine matrix without shear into TRS. Negative determinants flip X scale.
Transform to_transform(const Mat4& m);
Vec3 transform_point(const Mat4& m, Vec3 p);
Mat4 perspective(float fov_y_radians, float aspect, float z_near, float z_far);
Mat4 look_at(Vec3 eye, Vec3 target, Vec3 up);

}  // namespace fd
