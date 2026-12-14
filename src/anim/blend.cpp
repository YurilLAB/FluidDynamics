#include "fd/anim/blend.hpp"

#include <cassert>
#include <cstddef>
#include <type_traits>

#include "fd/core/simd.hpp"

namespace fd::anim {

static_assert(std::is_standard_layout_v<Transform> && sizeof(Transform) == 40, "SIMD blend assumes a packed Transform");
static_assert(offsetof(Transform, rotation) == 0 && offsetof(Transform, translation) == 16 &&
                  offsetof(Transform, scale) == 28,
              "SIMD blend assumes rotation, translation, scale order");

void blend_poses_scalar(std::span<const Transform> a, std::span<const Transform> b, float t, std::span<Transform> out) {
  assert(a.size() == b.size() && out.size() >= a.size());
  for (std::size_t i = 0; i < a.size(); ++i) out[i] = blend(a[i], b[i], t);
}

void blend_poses(std::span<const Transform> a, std::span<const Transform> b, float t, std::span<Transform> out) {
  assert(a.size() == b.size() && out.size() >= a.size());
  if constexpr (!simd::kEnabled) {
    blend_poses_scalar(a, b, t, out);
  } else {
    const simd::f32x4 vt = simd::splat(t);
    for (std::size_t i = 0; i < a.size(); ++i) {
      const float* pa = reinterpret_cast<const float*>(&a[i]);
      const float* pb = reinterpret_cast<const float*>(&b[i]);
      float* po = reinterpret_cast<float*>(&out[i]);
      // Rotation: shortest-path nlerp.
      const simd::f32x4 qa = simd::load(pa);
      simd::f32x4 qb = simd::load(pb);
      qb = simd::flip_sign_if(qb, simd::first(simd::dot4(qa, qb)) < 0.0f);
      const simd::f32x4 q = qa + (qb - qa) * vt;
      const simd::f32x4 len = simd::sqrt(simd::dot4(q, q));
      // Floats 4..9 are translation + scale: lerp them as [4..7] and [6..9]; the overlap
      // computes identical values, and both loads happen before either store.
      const simd::f32x4 ta = simd::load(pa + 4), tb = simd::load(pb + 4);
      const simd::f32x4 sa = simd::load(pa + 6), sb = simd::load(pb + 6);
      const simd::f32x4 tr = ta + (tb - ta) * vt;
      const simd::f32x4 sc = sa + (sb - sa) * vt;
      if (simd::first(len) > 1e-10f) {
        simd::store(po, simd::div(q, len));
      } else {
        po[0] = po[1] = po[2] = 0.0f;
        po[3] = 1.0f;
      }
      simd::store(po + 6, sc);
      simd::store(po + 4, tr);
    }
  }
}

void blend_poses_masked(std::span<const Transform> a, std::span<const Transform> b, float t, const BoneMask& mask,
                        std::span<Transform> out) {
  if (mask.empty()) {
    blend_poses(a, b, t, out);
    return;
  }
  for (std::size_t i = 0; i < a.size(); ++i) {
    const float w = t * mask.weight(static_cast<BoneIndex>(i));
    if (w <= 0.0f) {
      out[i] = a[i];
    } else if (w >= 1.0f) {
      out[i] = b[i];
    } else {
      out[i] = blend(a[i], b[i], w);
    }
  }
}

void make_additive(std::span<const Transform> source, std::span<const Transform> reference, std::span<Transform> delta) {
  for (std::size_t i = 0; i < source.size(); ++i) {
    const Transform& s = source[i];
    const Transform& r = reference[i];
    delta[i] = {normalize(conjugate(r.rotation) * s.rotation), s.translation - r.translation, s.scale / r.scale};
  }
}

void apply_additive(std::span<const Transform> base, std::span<const Transform> delta, float weight, const BoneMask& mask,
                    std::span<Transform> out) {
  for (std::size_t i = 0; i < base.size(); ++i) {
    const float w = weight * mask.weight(static_cast<BoneIndex>(i));
    const Transform& b = base[i];
    const Transform& d = delta[i];
    if (w <= 0.0f) {
      out[i] = b;
      continue;
    }
    const Quat dr = w >= 1.0f ? d.rotation : nlerp(Quat::identity(), d.rotation, w);
    out[i] = {normalize(b.rotation * dr), b.translation + d.translation * w, b.scale * lerp(Vec3::one(), d.scale, w)};
  }
}

// ---------------------------------------------------------------------------------------------
void PoseAccumulator::reset(std::size_t bone_count) {
  acc_.assign(bone_count, Acc{});
  first_.resize(bone_count);
  total_ = 0.0f;
  has_first_ = false;
}

void PoseAccumulator::add(std::span<const Transform> pose, float weight) {
  if (weight <= 0.0f) return;
  if (!has_first_) {
    for (std::size_t i = 0; i < acc_.size(); ++i) first_[i] = pose[i].rotation;
    has_first_ = true;
  }
  for (std::size_t i = 0; i < acc_.size(); ++i) {
    const Quat q = align_hemisphere(pose[i].rotation, first_[i]);
    Acc& a = acc_[i];
    a.rot = {a.rot.x + q.x * weight, a.rot.y + q.y * weight, a.rot.z + q.z * weight, a.rot.w + q.w * weight};
    a.trans += pose[i].translation * weight;
    a.scale += pose[i].scale * weight;
  }
  total_ += weight;
}

void PoseAccumulator::finish(std::span<const Transform> fallback, std::span<Transform> out) const {
  if (total_ <= 0.0f) {
    for (std::size_t i = 0; i < acc_.size(); ++i) out[i] = fallback[i];
    return;
  }
  const float inv = 1.0f / total_;
  for (std::size_t i = 0; i < acc_.size(); ++i) {
    const Acc& a = acc_[i];
    out[i] = {normalize(a.rot), a.trans * inv, a.scale * inv};
  }
}

}  // namespace fd::anim
