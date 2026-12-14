#pragma once
// Built-in rigs and procedural clips. They let tests, benchmarks and the demo run without any
// asset files, and they come in two bind styles so nothing quietly assumes identity bind
// rotations (real rigs from DCC tools almost never have them).

#include "fd/anim/clip.hpp"

namespace fd::rigs {

enum class BindStyle {
  Identity,     // every bone frame aligned with model axes
  BoneAligned,  // each bone's local +Y points at its child (Blender / Mixamo style)
};

/// ~1.8 m biped facing +Z, left side at +X. 50 bones including thumb/index/middle fingers.
Skeleton humanoid(BindStyle style = BindStyle::Identity);
/// Four-legged creature (3-segment legs, tail, neck) facing +Z.
Skeleton quadruped(BindStyle style = BindStyle::Identity);
/// root + `segments` bones, each `segment_length` along `direction`.
Skeleton chain(int segments, float segment_length, Vec3 direction = Vec3::unit_y());

struct LocomotionParams {
  const char* name = "walk";
  float cycle_seconds = 1.1f;  // one left + right step
  float hip_swing = 0.45f;     // radians
  float knee_flex = 0.7f;
  float arm_swing = 0.35f;
  float pelvis_bob = 0.025f;   // metres
  float spine_lean = 0.05f;    // radians, forward
  int keys_per_cycle = 32;
};
inline LocomotionParams walk_params() { return {}; }
inline LocomotionParams run_params() {
  return {"run", 0.7f, 0.8f, 1.3f, 0.6f, 0.05f, 0.18f, 32};
}

/// In-place looping locomotion cycle for a humanoid() rig of either bind style.
anim::AnimationClip locomotion_clip(const Skeleton& humanoid_skeleton, const LocomotionParams& params);
/// Looping idle: arms down, slow breathing.
anim::AnimationClip idle_clip(const Skeleton& humanoid_skeleton);
/// Single-pose clip: upper body leaned/twisted, used as an additive aim/lean layer.
anim::AnimationClip lean_pose_clip(const Skeleton& humanoid_skeleton, float pitch, float yaw);

/// Applies a rotation expressed about model-space axes at bone b's bind frame:
/// local = bind_local * conj(M) * r * M, with M the bone's bind model rotation.
Quat bind_relative_rotation(const Skeleton& skeleton, BoneIndex b, Quat model_space_rotation);

}  // namespace fd::rigs
