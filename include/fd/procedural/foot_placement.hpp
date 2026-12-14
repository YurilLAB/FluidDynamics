#pragma once
// Foot placement and ground adaptation.
//
// Animations are authored on flat ground at the character root's height. Each frame, for every
// leg, the ground under the animated ankle is ray-cast and the ankle target is offset by the
// ground's height relative to the root (so swing-phase lift is preserved). The pelvis drops by
// the lowest foot's offset so that leg can reach, feet are rotated to the ground normal while
// planted, and two-bone IK solves each leg. Every offset runs through a critically damped
// spring, so stepping onto a ledge eases in instead of popping.

#include <vector>

#include "fd/procedural/ground.hpp"
#include "fd/skeleton/modifier.hpp"

namespace fd::proc {

struct LegSetup {
  BoneIndex hip = kInvalidBone;    // thigh
  BoneIndex knee = kInvalidBone;   // calf
  BoneIndex ankle = kInvalidBone;  // foot
  float ankle_height = 0.08f;      // ankle above the sole when standing flat, metres
  Vec3 bend_hint = Vec3::unit_z(); // model-space knee direction for straight legs
};

struct FootPlacementSettings {
  float ray_start = 0.6f;        // cast from this far above the animated ankle
  float ray_length = 1.6f;
  float max_step_down = 0.5f;    // largest ground drop the pelvis will follow
  float max_step_up = 0.6f;
  float pelvis_halflife = 0.08f;
  float foot_halflife = 0.04f;
  float max_slope = deg_to_rad(50.0f);  // steeper normals are clamped when aligning feet
  bool align_feet = true;
  float plant_height = 0.06f;    // feet this far above their rest height are "in the air"
  float softness = 0.0f;         // two-bone soft reach (0 keeps flat-ground poses untouched)
};

struct LegDebug {
  Vec3 animated_ankle;  // world
  Vec3 target_ankle;    // world
  bool hit = false;
  Vec3 hit_point;
  Vec3 hit_normal;
  float offset = 0.0f;  // smoothed ground offset applied to this foot
  float plant = 0.0f;   // 0 in the air, 1 planted
};

class FootPlacement final : public PoseModifier {
 public:
  FootPlacement(BoneIndex pelvis, std::vector<LegSetup> legs, const GroundQuery* ground);

  FootPlacementSettings settings;
  void set_ground(const GroundQuery* g) { ground_ = g; }
  /// Clears spring state (after teleports).
  void reset();

  std::string_view name() const override { return "foot_placement"; }
  void apply(PoseContext& ctx) override;

  float pelvis_offset() const { return pelvis_offset_; }
  const std::vector<LegDebug>& debug() const { return debug_; }

 private:
  struct LegState {
    float offset = 0.0f, offset_vel = 0.0f;
    Quat align = Quat::identity();
    Vec3 align_vel;
  };
  BoneIndex pelvis_;
  std::vector<LegSetup> legs_;
  const GroundQuery* ground_;
  std::vector<LegState> state_;
  std::vector<LegDebug> debug_;
  float pelvis_offset_ = 0.0f, pelvis_vel_ = 0.0f;
  bool first_frame_ = true;
};

}  // namespace fd::proc
