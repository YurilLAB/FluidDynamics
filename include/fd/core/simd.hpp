#pragma once
// Minimal 4-wide float abstraction. SSE2 on x86-64 (always available there), scalar elsewhere.
// Kernels built on this are deterministic for a given build, but are not bit-identical to the
// scalar reference path because horizontal sums associate differently. Tests compare with a
// tolerance; benchmarks report both paths (see bench/).

#if defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#define FD_SIMD_SSE2 1
#include <emmintrin.h>
#endif

#include <cmath>

namespace fd::simd {

#if defined(FD_SIMD_SSE2)
inline constexpr bool kEnabled = true;
struct f32x4 {
  __m128 v;
};
inline f32x4 load(const float* p) { return {_mm_loadu_ps(p)}; }
inline void store(float* p, f32x4 a) { _mm_storeu_ps(p, a.v); }
inline f32x4 splat(float s) { return {_mm_set1_ps(s)}; }
inline f32x4 operator+(f32x4 a, f32x4 b) { return {_mm_add_ps(a.v, b.v)}; }
inline f32x4 operator-(f32x4 a, f32x4 b) { return {_mm_sub_ps(a.v, b.v)}; }
inline f32x4 operator*(f32x4 a, f32x4 b) { return {_mm_mul_ps(a.v, b.v)}; }
/// Horizontal dot product broadcast to all lanes.
inline f32x4 dot4(f32x4 a, f32x4 b) {
  __m128 m = _mm_mul_ps(a.v, b.v);
  __m128 s = _mm_add_ps(m, _mm_shuffle_ps(m, m, _MM_SHUFFLE(2, 3, 0, 1)));
  s = _mm_add_ps(s, _mm_shuffle_ps(s, s, _MM_SHUFFLE(1, 0, 3, 2)));
  return {s};
}
inline float first(f32x4 a) { return _mm_cvtss_f32(a.v); }
/// Flips the sign of every lane when `negative` is true, without branching on the data.
inline f32x4 flip_sign_if(f32x4 a, bool negative) {
  const __m128 mask = _mm_set1_ps(negative ? -0.0f : 0.0f);
  return {_mm_xor_ps(a.v, mask)};
}
inline f32x4 sqrt(f32x4 a) { return {_mm_sqrt_ps(a.v)}; }
inline f32x4 div(f32x4 a, f32x4 b) { return {_mm_div_ps(a.v, b.v)}; }
#else
inline constexpr bool kEnabled = false;
struct f32x4 {
  float v[4];
};
inline f32x4 load(const float* p) { return {{p[0], p[1], p[2], p[3]}}; }
inline void store(float* p, f32x4 a) { for (int i = 0; i < 4; ++i) p[i] = a.v[i]; }
inline f32x4 splat(float s) { return {{s, s, s, s}}; }
inline f32x4 operator+(f32x4 a, f32x4 b) { return {{a.v[0] + b.v[0], a.v[1] + b.v[1], a.v[2] + b.v[2], a.v[3] + b.v[3]}}; }
inline f32x4 operator-(f32x4 a, f32x4 b) { return {{a.v[0] - b.v[0], a.v[1] - b.v[1], a.v[2] - b.v[2], a.v[3] - b.v[3]}}; }
inline f32x4 operator*(f32x4 a, f32x4 b) { return {{a.v[0] * b.v[0], a.v[1] * b.v[1], a.v[2] * b.v[2], a.v[3] * b.v[3]}}; }
inline f32x4 dot4(f32x4 a, f32x4 b) {
  const float d = (a.v[0] * b.v[0] + a.v[1] * b.v[1]) + (a.v[2] * b.v[2] + a.v[3] * b.v[3]);
  return splat(d);
}
inline float first(f32x4 a) { return a.v[0]; }
inline f32x4 flip_sign_if(f32x4 a, bool negative) { return negative ? f32x4{{-a.v[0], -a.v[1], -a.v[2], -a.v[3]}} : a; }
inline f32x4 sqrt(f32x4 a) { return {{std::sqrt(a.v[0]), std::sqrt(a.v[1]), std::sqrt(a.v[2]), std::sqrt(a.v[3])}}; }
inline f32x4 div(f32x4 a, f32x4 b) { return {{a.v[0] / b.v[0], a.v[1] / b.v[1], a.v[2] / b.v[2], a.v[3] / b.v[3]}}; }
#endif

}  // namespace fd::simd
