#pragma once
// Balance: keeps the centre of mass over the support polygon.
//
// Bone masses (default: proportional to segment length, trunk weighted up) give a centre of
// mass; planted feet give a support polygon (convex hull on the ground plane). When the COM
// projection leaves the polygon (minus a margin) the pelvis shifts back over it through a
// spring, and the legs are re-solved so the feet stay where they were planted.

#include <vector>

#include "fd/procedural/foot_placement.hpp"

namespace fd::proc {

struct Vec2 {
  float x = 0.0f, z = 0.0f;
};

/// Convex hull (counter-clockwise) of points on the XZ plane. Andrew's monotone chain.
std::vector<Vec2> convex_hull(std::vector<Vec2> points);
/// Allocation-free variant: sorts `points` in place and writes the hull into `out`, reusing
/// both vectors' capacity.
void convex_hull(std::vector<Vec2>& points, std::vector<Vec2>& out);
/// Signed distance from p to the convex polygon (negative inside).
float signed_distance_to_polygon(Vec2 p, const std::vector<Vec2>& ccw_polygon, Vec2* closest = nullptr);

/// Mass-weighted centre of the skeleton in model space. Each bone's mass sits at the midpoint of
/// its segment (bone to parent).
Vec3 center_of_mass(const Skeleton& skeleton, std::span<const Transform> model, std::span<const float> masses);
/// Default masses: segment length, with spine/pelvis/head bones scaled by `trunk_factor`.
/// Roots and the segments hanging directly off a root (root -> pelvis locators) get no mass.
std::vector<float> default_masses(const Skeleton& skeleton, float trunk_factor = 4.0f);

struct BalanceSettings {
  float margin = 0.02f;           // metres inside the polygon edge that count as balanced
  float max_shift = 0.15f;        // pelvis correction limit, metres
  float halflife = 0.12f;
  float contact_height = 0.12f;   // support bones higher than this above the root plane are airborne
  float footprint_radius = 0.05f; // each contact joint covers this much sole around it
};

struct BalanceDebug {
  Vec3 com;                       // world
  std::vector<Vec2> support;      // world XZ hull
  float imbalance = 0.0f;         // signed distance of COM to the hull before correction
  Vec3 correction;                // world pelvis shift applied
  float pelvis_drop = 0.0f;       // extra lowering so the planted legs can still reach
};

class BalanceModifier final : public PoseModifier {
 public:
  /// `support_bones` define the polygon (e.g. foot + ball of both feet); `legs` are re-solved.
  BalanceModifier(const Skeleton& skeleton, BoneIndex pelvis, std::vector<BoneIndex> support_bones,
                  std::vector<LegSetup> legs);
  BalanceSettings settings;
  std::vector<float> masses;  // per bone; defaults from default_masses()

  std::string_view name() const override { return "balance"; }
  void apply(PoseContext& ctx) override;
  const BalanceDebug& debug() const { return debug_; }

 private:
  BoneIndex pelvis_;
  std::vector<BoneIndex> support_;
  std::vector<LegSetup> legs_;
  std::vector<Vec2> points_;
  std::vector<Vec3> ankles_;
  Vec3 shift_, shift_vel_;
  BalanceDebug debug_;
};

}  // namespace fd::proc
