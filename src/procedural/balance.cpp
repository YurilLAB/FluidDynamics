#include "fd/procedural/balance.hpp"

#include <algorithm>
#include <limits>

#include "fd/ik/solvers.hpp"
#include "fd/procedural/spring.hpp"

namespace fd::proc {

namespace {
float cross2(Vec2 o, Vec2 a, Vec2 b) { return (a.x - o.x) * (b.z - o.z) - (a.z - o.z) * (b.x - o.x); }

Vec2 closest_on_segment(Vec2 p, Vec2 a, Vec2 b) {
  const float ex = b.x - a.x, ez = b.z - a.z;
  const float len_sq = ex * ex + ez * ez;
  const float t = len_sq > 0.0f ? saturate(((p.x - a.x) * ex + (p.z - a.z) * ez) / len_sq) : 0.0f;
  return {a.x + ex * t, a.z + ez * t};
}

float dist2(Vec2 a, Vec2 b) { return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.z - b.z) * (a.z - b.z)); }

bool is_trunk(const std::string& n) {
  for (const char* k : {"spine", "pelvis", "chest", "neck", "head"}) {
    if (n.find(k) != std::string::npos) return true;
  }
  return false;
}
}  // namespace

std::vector<Vec2> convex_hull(std::vector<Vec2> pts) {
  std::vector<Vec2> out;
  convex_hull(pts, out);
  return out;
}

void convex_hull(std::vector<Vec2>& pts, std::vector<Vec2>& h) {
  std::sort(pts.begin(), pts.end(), [](Vec2 a, Vec2 b) { return a.x < b.x || (a.x == b.x && a.z < b.z); });
  pts.erase(std::unique(pts.begin(), pts.end(), [](Vec2 a, Vec2 b) { return a.x == b.x && a.z == b.z; }), pts.end());
  if (pts.size() < 3) {
    h.assign(pts.begin(), pts.end());
    return;
  }
  h.resize(2 * pts.size());
  std::size_t k = 0;
  for (const Vec2& p : pts) {
    while (k >= 2 && cross2(h[k - 2], h[k - 1], p) <= 0.0f) --k;
    h[k++] = p;
  }
  for (std::size_t i = pts.size() - 1, t = k + 1; i-- > 0;) {
    while (k >= t && cross2(h[k - 2], h[k - 1], pts[i]) <= 0.0f) --k;
    h[k++] = pts[i];
  }
  h.resize(k - 1);
}

float signed_distance_to_polygon(Vec2 p, const std::vector<Vec2>& poly, Vec2* closest) {
  const std::size_t n = poly.size();
  if (n == 0) return std::numeric_limits<float>::infinity();
  if (n == 1) {
    if (closest) *closest = poly[0];
    return dist2(p, poly[0]);
  }
  float best = std::numeric_limits<float>::infinity();
  Vec2 best_pt = poly[0];
  bool inside = n >= 3;
  for (std::size_t i = 0; i < n; ++i) {
    const Vec2 a = poly[i], b = poly[(i + 1) % n];
    if (n == 2 && i == 1) break;
    const Vec2 c = closest_on_segment(p, a, b);
    const float d = dist2(p, c);
    if (d < best) {
      best = d;
      best_pt = c;
    }
    if (cross2(a, b, p) < 0.0f) inside = false;
  }
  if (closest) *closest = best_pt;
  return inside ? -best : best;
}

Vec3 center_of_mass(const Skeleton& s, std::span<const Transform> model, std::span<const float> masses) {
  Vec3 sum;
  float total = 0.0f;
  for (std::size_t i = 0; i < s.bone_count(); ++i) {
    const float m = i < masses.size() ? masses[i] : 0.0f;
    if (m <= 0.0f) continue;
    const BoneIndex p = s.parent(static_cast<BoneIndex>(i));
    const Vec3 pos = p == kInvalidBone ? model[i].translation
                                       : (model[i].translation + model[static_cast<std::size_t>(p)].translation) * 0.5f;
    sum += pos * m;
    total += m;
  }
  return total > 0.0f ? sum / total : Vec3::zero();
}

std::vector<float> default_masses(const Skeleton& s, float trunk_factor) {
  std::vector<float> m(s.bone_count(), 0.0f);
  for (std::size_t i = 0; i < m.size(); ++i) {
    const BoneIndex p = s.parent(static_cast<BoneIndex>(i));
    // Skip roots, and segments hanging off a root: in game rigs the root is a ground locator,
    // so "root -> pelvis" is not a body segment.
    if (p == kInvalidBone || s.parent(p) == kInvalidBone) continue;
    float len = distance(s.bind_model()[i].translation, s.bind_model()[static_cast<std::size_t>(p)].translation);
    if (is_trunk(s.name(static_cast<BoneIndex>(i)))) len *= trunk_factor;
    m[i] = len;
  }
  return m;
}

// ---------------------------------------------------------------------------------------------
BalanceModifier::BalanceModifier(const Skeleton& skeleton, BoneIndex pelvis, std::vector<BoneIndex> support_bones,
                                 std::vector<LegSetup> legs)
    : masses(default_masses(skeleton)), pelvis_(pelvis), support_(std::move(support_bones)), legs_(std::move(legs)) {
  priority = 10;
}

void BalanceModifier::apply(PoseContext& ctx) {
  const Skeleton& s = *ctx.skeleton;
  const float root_h = ctx.world.translation.y;
  points_.clear();
  for (BoneIndex b : support_) {
    if (!s.valid_index(b)) continue;
    const Vec3 p = ctx.bone_world_position(b);
    if (p.y - root_h > settings.contact_height) continue;
    const float r = settings.footprint_radius;  // joints are not the sole: widen each contact
    points_.push_back({p.x - r, p.z - r});
    points_.push_back({p.x + r, p.z - r});
    points_.push_back({p.x + r, p.z + r});
    points_.push_back({p.x - r, p.z + r});
  }
  convex_hull(points_, debug_.support);
  debug_.com = ctx.model_to_world(center_of_mass(s, ctx.model, masses));
  const Vec2 com{debug_.com.x, debug_.com.z};

  Vec3 goal = Vec3::zero();
  debug_.imbalance = 0.0f;
  if (!debug_.support.empty()) {
    Vec2 c;
    const float d = signed_distance_to_polygon(com, debug_.support, &c);
    debug_.imbalance = d;
    if (d > -settings.margin) {
      Vec3 inward = d > 0.0f ? Vec3{c.x - com.x, 0.0f, c.z - com.z} : Vec3{com.x - c.x, 0.0f, com.z - c.z};
      if (debug_.support.size() >= 3 || d > 0.0f) {
        inward = normalize(inward, Vec3::zero());
        goal = inward * std::min(d + settings.margin, settings.max_shift);
      }
    }
  }
  spring_damper(shift_, shift_vel_, goal, settings.halflife, ctx.dt);
  debug_.correction = shift_;
  if (!s.valid_index(pelvis_) || length_sq(shift_) < 1e-12f) return;

  ankles_.resize(legs_.size());
  for (std::size_t i = 0; i < legs_.size(); ++i) ankles_[i] = ctx.bone_model_position(legs_[i].ankle);
  // Moving the hips sideways with the feet planted straightens the legs; lower the pelvis just
  // enough that every leg stays within 99.5% of its reach so the feet can stay put.
  const Vec3 shift_model = inverse_transform_vector(ctx.world, shift_);
  const Vec3 up_model = normalize(ctx.world_dir_to_model(Vec3::unit_y()));
  float drop = 0.0f;
  for (std::size_t i = 0; i < legs_.size(); ++i) {
    const Vec3 hip = ctx.bone_model_position(legs_[i].hip) + shift_model;
    const float reach = 0.995f * (distance(ctx.bone_model_position(legs_[i].hip), ctx.bone_model_position(legs_[i].knee)) +
                                  distance(ctx.bone_model_position(legs_[i].knee), ankles_[i]));
    const Vec3 d = hip - ankles_[i];
    const float vertical = dot(d, up_model);
    const float horizontal = length(reject(d, up_model));
    if (horizontal < reach && length(d) > reach) drop = std::max(drop, vertical - std::sqrt(reach * reach - horizontal * horizontal));
  }
  drop = std::min(drop, settings.max_shift);
  debug_.pelvis_drop = drop;
  const auto pi = static_cast<std::size_t>(pelvis_);
  Transform pm = ctx.model[pi];
  pm.translation += shift_model - up_model * drop;
  const BoneIndex parent = s.parent(pelvis_);
  ctx.local[pi] = parent == kInvalidBone ? pm : to_local(ctx.model[static_cast<std::size_t>(parent)], pm);
  ctx.refresh_model(pelvis_);
  for (std::size_t i = 0; i < legs_.size(); ++i) {
    ik::TwoBoneParams p;
    p.bend_hint = legs_[i].bend_hint;
    ik::solve_two_bone(s, legs_[i].hip, legs_[i].knee, legs_[i].ankle, ankles_[i], p, ctx.local, ctx.model);
  }
}

}  // namespace fd::proc
