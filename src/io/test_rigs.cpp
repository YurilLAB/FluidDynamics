#include "fd/io/test_rigs.hpp"

#include <algorithm>
#include <string>
#include <vector>

namespace fd::rigs {

namespace {

struct JointSpec {
  std::string name;
  std::string parent;
  Vec3 pos;                // model-space position
  std::string aim_child;   // bone the local +Y axis points at (BoneAligned); empty = first child
};

Skeleton build(const std::vector<JointSpec>& joints, BindStyle style) {
  const std::size_t n = joints.size();
  std::vector<Quat> model_rot(n, Quat::identity());
  auto index_of = [&](const std::string& name) -> std::size_t {
    for (std::size_t i = 0; i < n; ++i) {
      if (joints[i].name == name) return i;
    }
    return SIZE_MAX;
  };
  if (style == BindStyle::BoneAligned) {
    for (std::size_t i = 0; i < n; ++i) {
      std::size_t child = SIZE_MAX;
      if (!joints[i].aim_child.empty()) child = index_of(joints[i].aim_child);
      for (std::size_t j = 0; j < n && child == SIZE_MAX; ++j) {
        if (joints[j].parent == joints[i].name) child = j;
      }
      const float twist = 0.37f * static_cast<float>(i % 5);  // arbitrary, deterministic twist
      if (child != SIZE_MAX) {
        const Vec3 dir = normalize(joints[child].pos - joints[i].pos);
        model_rot[i] = normalize(from_to(Vec3::unit_y(), dir) * from_axis_angle(Vec3::unit_y(), twist));
      } else if (!joints[i].parent.empty()) {
        model_rot[i] = model_rot[index_of(joints[i].parent)];  // leaf: inherit parent frame
      }
    }
  }
  SkeletonBuilder builder;
  for (std::size_t i = 0; i < n; ++i) {
    const Transform model{model_rot[i], joints[i].pos, Vec3::one()};
    Transform local = model;
    if (!joints[i].parent.empty()) {
      const std::size_t p = index_of(joints[i].parent);
      local = to_local(Transform{model_rot[p], joints[p].pos, Vec3::one()}, model);
    }
    builder.add_bone(joints[i].name, joints[i].parent, local);
  }
  auto result = builder.build();
  return result ? std::move(result).value() : Skeleton{};
}

Quat axis(Vec3 a, float radians) { return from_axis_angle(a, radians); }

void key_rotation(anim::AnimationClip& clip, const Skeleton& s, const char* bone, float t, Quat model_space_rot) {
  const BoneIndex b = s.find(bone);
  if (b == kInvalidBone) return;
  clip.track(b).rotation.add(t, bind_relative_rotation(s, b, model_space_rot));
}

}  // namespace

Quat bind_relative_rotation(const Skeleton& skeleton, BoneIndex b, Quat r) {
  const Quat m = skeleton.bind_model()[static_cast<std::size_t>(b)].rotation;
  const Quat l = skeleton.bind_local()[static_cast<std::size_t>(b)].rotation;
  return normalize(l * conjugate(m) * r * m);
}

Skeleton humanoid(BindStyle style) {
  std::vector<JointSpec> j = {
      {"root", "", {0, 0, 0}, "pelvis"},
      {"pelvis", "root", {0, 0.95f, 0}, "spine_01"},
      {"spine_01", "pelvis", {0, 1.05f, 0}, ""},
      {"spine_02", "spine_01", {0, 1.20f, 0}, ""},
      {"spine_03", "spine_02", {0, 1.35f, 0}, "neck"},
      {"neck", "spine_03", {0, 1.50f, 0}, ""},
      {"head", "neck", {0, 1.60f, 0}, ""},
      {"head_end", "head", {0, 1.80f, 0}, ""},
  };
  for (int side = 0; side < 2; ++side) {
    const float s = side == 0 ? 1.0f : -1.0f;
    const std::string x = side == 0 ? "_l" : "_r";
    j.push_back({"clavicle" + x, "spine_03", {0.05f * s, 1.45f, 0}, ""});
    j.push_back({"upperarm" + x, "clavicle" + x, {0.18f * s, 1.45f, 0}, ""});
    j.push_back({"lowerarm" + x, "upperarm" + x, {0.46f * s, 1.45f, -0.01f}, ""});
    j.push_back({"hand" + x, "lowerarm" + x, {0.71f * s, 1.45f, 0}, "middle_01" + x});
    const struct { const char* name; Vec3 p[4]; } fingers[] = {
        {"thumb", {{0.74f, 1.43f, 0.03f}, {0.77f, 1.42f, 0.05f}, {0.79f, 1.41f, 0.07f}, {0.81f, 1.40f, 0.085f}}},
        {"index", {{0.80f, 1.45f, 0.025f}, {0.845f, 1.45f, 0.025f}, {0.875f, 1.45f, 0.025f}, {0.90f, 1.45f, 0.025f}}},
        {"middle", {{0.81f, 1.45f, 0.0f}, {0.855f, 1.45f, 0.0f}, {0.89f, 1.45f, 0.0f}, {0.915f, 1.45f, 0.0f}}},
    };
    for (const auto& f : fingers) {
      std::string parent = "hand" + x;
      for (int k = 0; k < 4; ++k) {
        const std::string name = std::string(f.name) + "_0" + std::to_string(k + 1) + x;
        j.push_back({name, parent, {f.p[k].x * s, f.p[k].y, f.p[k].z}, ""});
        parent = name;
      }
    }
    j.push_back({"thigh" + x, "pelvis", {0.1f * s, 0.90f, 0}, ""});
    j.push_back({"calf" + x, "thigh" + x, {0.1f * s, 0.48f, 0.02f}, ""});
    j.push_back({"foot" + x, "calf" + x, {0.1f * s, 0.08f, 0}, ""});
    j.push_back({"ball" + x, "foot" + x, {0.1f * s, 0.02f, 0.13f}, ""});
    j.push_back({"toe" + x, "ball" + x, {0.1f * s, 0.02f, 0.19f}, ""});
  }
  return build(j, style);
}

Skeleton quadruped(BindStyle style) {
  std::vector<JointSpec> j = {
      {"root", "", {0, 0, 0}, "pelvis"},
      {"pelvis", "root", {0, 0.70f, -0.40f}, "spine_01"},
      {"spine_01", "pelvis", {0, 0.72f, -0.15f}, ""},
      {"spine_02", "spine_01", {0, 0.74f, 0.10f}, ""},
      {"chest", "spine_02", {0, 0.74f, 0.35f}, "neck"},
      {"neck", "chest", {0, 0.85f, 0.50f}, ""},
      {"head", "neck", {0, 1.00f, 0.65f}, ""},
      {"head_end", "head", {0, 0.98f, 0.85f}, ""},
      {"tail_01", "pelvis", {0, 0.72f, -0.50f}, ""},
      {"tail_02", "tail_01", {0, 0.68f, -0.70f}, ""},
      {"tail_03", "tail_02", {0, 0.62f, -0.88f}, ""},
      {"tail_end", "tail_03", {0, 0.56f, -1.02f}, ""},
  };
  for (int side = 0; side < 2; ++side) {
    const float s = side == 0 ? 1.0f : -1.0f;
    const std::string x = side == 0 ? "_l" : "_r";
    j.push_back({"front_upper" + x, "chest", {0.15f * s, 0.65f, 0.38f}, ""});
    j.push_back({"front_lower" + x, "front_upper" + x, {0.15f * s, 0.40f, 0.33f}, ""});
    j.push_back({"front_wrist" + x, "front_lower" + x, {0.15f * s, 0.15f, 0.37f}, ""});
    j.push_back({"front_paw" + x, "front_wrist" + x, {0.15f * s, 0.02f, 0.42f}, ""});
    j.push_back({"hind_upper" + x, "pelvis", {0.14f * s, 0.65f, -0.38f}, ""});
    j.push_back({"hind_lower" + x, "hind_upper" + x, {0.14f * s, 0.42f, -0.28f}, ""});
    j.push_back({"hind_hock" + x, "hind_lower" + x, {0.14f * s, 0.18f, -0.42f}, ""});
    j.push_back({"hind_paw" + x, "hind_hock" + x, {0.14f * s, 0.02f, -0.38f}, ""});
  }
  return build(j, style);
}

Skeleton chain(int segments, float segment_length, Vec3 direction) {
  const Vec3 d = normalize(direction);
  SkeletonBuilder b;
  b.add_bone("root", "", Transform::identity());
  std::string parent = "root";
  for (int i = 1; i <= segments; ++i) {
    const std::string name = "bone_" + std::to_string(i);
    b.add_bone(name, parent, Transform::from_translation(d * segment_length));
    parent = name;
  }
  auto r = b.build();
  return r ? std::move(r).value() : Skeleton{};
}

anim::AnimationClip locomotion_clip(const Skeleton& s, const LocomotionParams& p) {
  anim::AnimationClip clip(p.name, p.cycle_seconds, s.bone_count());
  const Vec3 X = Vec3::unit_x(), Y = Vec3::unit_y(), Z = Vec3::unit_z();
  const BoneIndex pelvis = s.find("pelvis");
  for (int k = 0; k <= p.keys_per_cycle; ++k) {
    const float u = static_cast<float>(k) / static_cast<float>(p.keys_per_cycle);
    const float t = u * p.cycle_seconds;
    const float ph = u * kTwoPi;
    const float sn = std::sin(ph), cs = std::cos(ph);
    const float knee_l = 0.08f + p.knee_flex * std::pow(std::max(0.0f, cs), 2.0f);
    const float knee_r = 0.08f + p.knee_flex * std::pow(std::max(0.0f, -cs), 2.0f);
    const float hip_l = -p.hip_swing * sn, hip_r = p.hip_swing * sn;

    key_rotation(clip, s, "thigh_l", t, axis(X, hip_l));
    key_rotation(clip, s, "thigh_r", t, axis(X, hip_r));
    key_rotation(clip, s, "calf_l", t, axis(X, knee_l));
    key_rotation(clip, s, "calf_r", t, axis(X, knee_r));
    key_rotation(clip, s, "foot_l", t, axis(X, -0.7f * (hip_l + knee_l)));
    key_rotation(clip, s, "foot_r", t, axis(X, -0.7f * (hip_r + knee_r)));
    key_rotation(clip, s, "upperarm_l", t, axis(X, p.arm_swing * sn) * axis(Z, -1.3f));
    key_rotation(clip, s, "upperarm_r", t, axis(X, -p.arm_swing * sn) * axis(Z, 1.3f));
    key_rotation(clip, s, "lowerarm_l", t, axis(Y, -(0.3f + 0.25f * std::max(0.0f, -sn))));
    key_rotation(clip, s, "lowerarm_r", t, axis(Y, 0.3f + 0.25f * std::max(0.0f, sn)));
    key_rotation(clip, s, "pelvis", t, axis(Y, 0.08f * sn));
    key_rotation(clip, s, "spine_01", t, axis(X, p.spine_lean) * axis(Y, -0.06f * sn));
    if (pelvis != kInvalidBone) {
      const Vec3 bind_t = s.bind_local()[static_cast<std::size_t>(pelvis)].translation;
      clip.track(pelvis).translation.add(t, bind_t + Vec3{0.0f, p.pelvis_bob * std::cos(2.0f * ph), 0.0f});
    }
  }
  return clip;
}

anim::AnimationClip idle_clip(const Skeleton& s) {
  constexpr float kDuration = 3.0f;
  constexpr int kKeys = 24;
  anim::AnimationClip clip("idle", kDuration, s.bone_count());
  const Vec3 X = Vec3::unit_x(), Y = Vec3::unit_y(), Z = Vec3::unit_z();
  for (int k = 0; k <= kKeys; ++k) {
    const float u = static_cast<float>(k) / kKeys;
    const float t = u * kDuration;
    const float breath = std::sin(u * kTwoPi);
    key_rotation(clip, s, "spine_02", t, axis(X, 0.02f * breath));
    key_rotation(clip, s, "upperarm_l", t, axis(Z, -1.35f + 0.02f * breath));
    key_rotation(clip, s, "upperarm_r", t, axis(Z, 1.35f - 0.02f * breath));
    key_rotation(clip, s, "lowerarm_l", t, axis(Y, -0.25f));
    key_rotation(clip, s, "lowerarm_r", t, axis(Y, 0.25f));
  }
  return clip;
}

anim::AnimationClip lean_pose_clip(const Skeleton& s, float pitch, float yaw) {
  anim::AnimationClip clip("lean", 1.0f, s.bone_count());
  const Quat r = from_axis_angle(Vec3::unit_y(), yaw / 3.0f) * from_axis_angle(Vec3::unit_x(), pitch / 3.0f);
  for (const char* bone : {"spine_01", "spine_02", "spine_03"}) key_rotation(clip, s, bone, 0.0f, r);
  return clip;
}

}  // namespace fd::rigs
