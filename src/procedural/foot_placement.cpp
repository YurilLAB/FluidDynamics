#include "fd/procedural/foot_placement.hpp"

#include <algorithm>

#include "fd/ik/solvers.hpp"
#include "fd/procedural/spring.hpp"

namespace fd::proc {

FootPlacement::FootPlacement(BoneIndex pelvis, std::vector<LegSetup> legs, const GroundQuery* ground)
    : pelvis_(pelvis), legs_(std::move(legs)), ground_(ground), state_(legs_.size()), debug_(legs_.size()) {
  priority = 20;
}

void FootPlacement::reset() {
  for (LegState& s : state_) s = LegState{};
  pelvis_offset_ = pelvis_vel_ = 0.0f;
  first_frame_ = true;
}

void FootPlacement::apply(PoseContext& ctx) {
  const Skeleton& s = *ctx.skeleton;
  const Vec3 up = Vec3::unit_y();
  const float root_h = ctx.world.translation.y;
  const float dt = ctx.dt;
  const FootPlacementSettings& cfg = settings;

  // 1. Ground offsets under each animated ankle.
  float pelvis_goal = 0.0f;
  for (std::size_t i = 0; i < legs_.size(); ++i) {
    const LegSetup& leg = legs_[i];
    LegDebug& d = debug_[i];
    LegState& st = state_[i];
    d.animated_ankle = ctx.bone_world_position(leg.ankle);
    d.hit = false;
    float goal = 0.0f;
    if (ground_ != nullptr) {
      if (auto hit = ground_->raycast(d.animated_ankle + up * cfg.ray_start, -up, cfg.ray_length)) {
        d.hit = true;
        d.hit_point = hit->point;
        d.hit_normal = hit->normal;
        goal = clamp(hit->point.y - root_h, -cfg.max_step_down, cfg.max_step_up);
      }
    }
    const float lift = (d.animated_ankle.y - root_h) - leg.ankle_height;
    d.plant = 1.0f - saturate(lift / std::max(cfg.plant_height, 1e-4f));
    if (first_frame_) {
      st.offset = goal;
      st.offset_vel = 0.0f;
    } else {
      spring_damper(st.offset, st.offset_vel, goal, cfg.foot_halflife, dt);
    }
    d.offset = st.offset;
    pelvis_goal = std::min(pelvis_goal, goal);
  }

  // 2. Lower the pelvis so the lowest foot can reach its ground.
  if (first_frame_) {
    pelvis_offset_ = pelvis_goal;
    pelvis_vel_ = 0.0f;
  } else {
    spring_damper(pelvis_offset_, pelvis_vel_, pelvis_goal, cfg.pelvis_halflife, dt);
  }
  if (s.valid_index(pelvis_) && pelvis_offset_ != 0.0f) {
    const auto pi = static_cast<std::size_t>(pelvis_);
    Transform pm = ctx.model[pi];
    pm.translation += inverse_transform_vector(ctx.world, up * pelvis_offset_);
    const BoneIndex parent = s.parent(pelvis_);
    ctx.local[pi] = parent == kInvalidBone ? pm : to_local(ctx.model[static_cast<std::size_t>(parent)], pm);
    ctx.refresh_model(pelvis_);
  }

  // 3. Solve each leg to its offset ankle, aligning planted feet with the ground.
  for (std::size_t i = 0; i < legs_.size(); ++i) {
    const LegSetup& leg = legs_[i];
    LegDebug& d = debug_[i];
    LegState& st = state_[i];
    d.target_ankle = d.animated_ankle + up * st.offset;

    Quat align_goal = Quat::identity();
    if (cfg.align_feet && d.hit) {
      Vec3 n = d.hit_normal;
      const float a = safe_acos(dot(up, n));
      if (a > cfg.max_slope && a > 0.0f) n = rotate(pow(from_to(up, n), cfg.max_slope / a), up);
      align_goal = nlerp(Quat::identity(), from_to(up, n), d.plant);
    }
    if (first_frame_) {
      st.align = align_goal;
      st.align_vel = Vec3::zero();
    } else {
      spring_damper(st.align, st.align_vel, align_goal, cfg.foot_halflife, dt);
    }

    const auto ai = static_cast<std::size_t>(leg.ankle);
    const Quat foot_world = ctx.world.rotation * ctx.model[ai].rotation;
    ik::TwoBoneParams p;
    p.softness = cfg.softness;
    p.bend_hint = leg.bend_hint;
    p.tip_rotation = normalize(conjugate(ctx.world.rotation) * (st.align * foot_world));
    ik::solve_two_bone(s, leg.hip, leg.knee, leg.ankle, ctx.world_to_model(d.target_ankle), p, ctx.local, ctx.model);
  }
  first_frame_ = false;
}

}  // namespace fd::proc
