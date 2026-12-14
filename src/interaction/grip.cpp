#include "fd/interaction/grip.hpp"

#include <algorithm>

#include "fd/ik/solvers.hpp"

namespace fd::interact {

Transform grip_on_cylinder(const CylinderHandle& handle, const Transform& object_world, Vec3 hand_world) {
  const Transform frame = object_world * handle.frame;
  const Vec3 axis = normalize(transform_vector(frame, Vec3::unit_y()));
  const Vec3 centre = frame.translation;
  const float along = clamp(dot(hand_world - centre, axis), -handle.half_length, handle.half_length);
  const Vec3 on_axis = centre + axis * along;
  Vec3 out = reject(hand_world - on_axis, axis);
  out = length_sq(out) > 1e-12f ? normalize(out) : any_orthogonal(axis);
  return {from_basis(cross(axis, out), axis, out), on_axis + out * handle.radius, Vec3::one()};
}

FingerChain FingerChain::make(const Skeleton& s, std::vector<BoneIndex> bones, Vec3 curl_axis_model, float max_curl) {
  FingerChain f;
  f.max_curl = max_curl;
  for (BoneIndex b : bones) {
    f.curl_axis.push_back(normalize(rotate(conjugate(s.bind_model()[static_cast<std::size_t>(b)].rotation), curl_axis_model)));
  }
  f.bones = std::move(bones);
  return f;
}

namespace {

// Applies curl c in [0,1] to one finger on top of `base` local rotations; refreshes the finger.
void set_curl(const Skeleton& s, const FingerChain& f, std::span<const Quat> base, float c, std::span<Transform> local,
              std::span<Transform> model) {
  for (std::size_t j = 0; j + 1 < f.bones.size(); ++j) {
    const auto b = static_cast<std::size_t>(f.bones[j]);
    local[b].rotation = normalize(base[j] * from_axis_angle(f.curl_axis[j], c * f.max_curl));
  }
  ik::detail::chain_fk(s, f.bones, 0, local, model);
}

// Distance between segment [a, b] and the infinite line through p along unit u.
float segment_line_distance(Vec3 a, Vec3 b, Vec3 p, Vec3 u) {
  const Vec3 pa = reject(a - p, u), pb = reject(b - p, u);
  const Vec3 ab = pb - pa;
  const float len_sq = length_sq(ab);
  const float t = len_sq > 0.0f ? saturate(-dot(pa, ab) / len_sq) : 0.0f;
  return length(pa + ab * t);
}

// Closest approach of any finger segment to the handle axis.
float finger_axis_distance(const FingerChain& f, std::span<const Transform> model, Vec3 p, Vec3 u) {
  float d = 3.4e38f;
  for (std::size_t j = 0; j + 1 < f.bones.size(); ++j) {
    d = std::min(d, segment_line_distance(model[static_cast<std::size_t>(f.bones[j])].translation,
                                          model[static_cast<std::size_t>(f.bones[j + 1])].translation, p, u));
  }
  return d;
}

}  // namespace

float curl_fingers_to_cylinder(const Skeleton& s, std::span<const FingerChain> fingers, Vec3 axis_point, Vec3 axis_dir,
                               float radius, float amount, std::span<Transform> local, std::span<Transform> model) {
  float err_sum = 0.0f;
  int counted = 0;
  Quat base[8];
  for (const FingerChain& f : fingers) {
    if (f.bones.size() < 2 || f.bones.size() > 8 || f.curl_axis.size() != f.bones.size()) continue;
    for (std::size_t j = 0; j < f.bones.size(); ++j) base[j] = local[static_cast<std::size_t>(f.bones[j])].rotation;
    const std::span<const Quat> base_span(base, f.bones.size());
    auto gap = [&](float c) {
      set_curl(s, f, base_span, c, local, model);
      return finger_axis_distance(f, model, axis_point, axis_dir) - radius;
    };
    // First contact: march from the open hand, then bisect the bracket. If the handle is out of
    // the finger's reach, stop at the closest approach instead of clenching a full fist.
    float c_hit = 0.0f;
    float lo = 0.0f;
    const float g0 = gap(0.0f);
    if (g0 > 0.0f) {
      float best_gap = g0, best_c = 0.0f;
      bool touched = false;
      for (int k = 1; k <= 20 && !touched; ++k) {
        const float c = static_cast<float>(k) / 20.0f;
        const float g = gap(c);
        if (g <= 0.0f) {
          float hi = c;
          for (int i = 0; i < 16; ++i) {
            const float mid = 0.5f * (lo + hi);
            (gap(mid) > 0.0f ? lo : hi) = mid;
          }
          c_hit = hi;
          touched = true;
        } else {
          if (g < best_gap) {
            best_gap = g;
            best_c = c;
          }
          lo = c;
        }
      }
      if (!touched) c_hit = best_c;
    }
    set_curl(s, f, base_span, c_hit * saturate(amount), local, model);
    err_sum += std::fabs(finger_axis_distance(f, model, axis_point, axis_dir) - radius);
    ++counted;
  }
  return counted > 0 ? err_sum / static_cast<float>(counted) : 0.0f;
}

// ---------------------------------------------------------------------------------------------
GripController::GripController(ArmSetup left, ArmSetup right) {
  hands_[0].arm = std::move(left);
  hands_[1].arm = std::move(right);
  priority = 35;
}

void GripController::grab(Hand hand, const GripTarget& target, float blend_seconds) {
  HandState& h = hands_[static_cast<int>(hand)];
  h.target = target;
  h.goal_weight = 1.0f;
  h.rate = blend_seconds > 0.0f ? 1.0f / blend_seconds : 1e9f;
}

void GripController::release(Hand hand, float blend_seconds) {
  HandState& h = hands_[static_cast<int>(hand)];
  h.goal_weight = 0.0f;
  h.rate = blend_seconds > 0.0f ? 1.0f / blend_seconds : 1e9f;
}

void GripController::set_target(Hand hand, const GripTarget& target) { hands_[static_cast<int>(hand)].target = target; }

void GripController::apply(PoseContext& ctx) {
  const Skeleton& s = *ctx.skeleton;
  for (HandState& h : hands_) {
    const float step = h.rate * ctx.dt;
    h.weight = h.weight < h.goal_weight ? std::min(h.goal_weight, h.weight + step) : std::max(h.goal_weight, h.weight - step);
    if (h.weight <= 0.0f || !s.valid_index(h.arm.hand)) continue;

    // Object frame in world space; bone-relative targets use the pose as it is right now.
    Transform object_world = h.target.object;
    if (h.target.space == GripTarget::Space::Bone && s.valid_index(h.target.bone)) {
      object_world = ctx.world * ctx.model[static_cast<std::size_t>(h.target.bone)] * h.target.object;
    }
    h.goal = object_world * h.target.grip;
    const Transform hand_world = h.goal * inverse(h.arm.palm);
    const float w = smoothstep(h.weight);
    ik::TwoBoneParams p;
    p.weight = w;
    p.tip_rotation = normalize(conjugate(ctx.world.rotation) * hand_world.rotation);
    ik::solve_two_bone(s, h.arm.upper, h.arm.lower, h.arm.hand, ctx.world_to_model(hand_world.translation), p, ctx.local,
                       ctx.model);
    if (h.target.handle && !h.arm.fingers.empty()) {
      const Transform handle = to_local(ctx.world, object_world * h.target.handle->frame);  // model space
      const Vec3 axis = normalize(transform_vector(handle, Vec3::unit_y()));
      h.finger_error = curl_fingers_to_cylinder(s, h.arm.fingers, handle.translation, axis, h.target.handle->radius, w,
                                                ctx.local, ctx.model);
    }
    ctx.refresh_model(h.arm.upper);
  }
}

}  // namespace fd::interact
