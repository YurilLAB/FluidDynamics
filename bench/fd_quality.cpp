// Quality audit: measures how believable contacts and physical reactions are, so changes to
// feet, hands and physics can be judged by numbers instead of by eye. It records a baseline
// (docs/quality_baseline.json); targets and their sources are in docs/QUALITY.md.
//
//   fd_quality [--json path]
//
// Every scenario is deterministic (fixed time step, no randomness).
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include "fd/anim/sources.hpp"
#include "fd/interaction/grip.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd/physics/physical_animation.hpp"
#include "fd/procedural/balance.hpp"
#include "fd/procedural/foot_placement.hpp"
#include "fd/procedural/locomotion.hpp"

using namespace fd;

namespace {

constexpr float kDt = 1.0f / 60.0f;
constexpr double kRadToDeg = 57.29577951308232;

std::vector<std::pair<std::string, double>> g_records;
float g_ragdoll_radius = 0.0f;  // --ragdoll-radius: experiment with the collision sphere size
void record(const std::string& key, double value) { g_records.emplace_back(key, value); }

struct Stats {
  std::vector<float> v;
  void add(float x) { v.push_back(x); }
  double max() const { return v.empty() ? 0.0 : static_cast<double>(*std::max_element(v.begin(), v.end())); }
  double mean() const {
    double s = 0.0;
    for (float x : v) s += static_cast<double>(x);
    return v.empty() ? 0.0 : s / static_cast<double>(v.size());
  }
  double p95() const {
    if (v.empty()) return 0.0;
    std::vector<float> c = v;
    const auto k = static_cast<std::size_t>(0.95 * static_cast<double>(c.size() - 1));
    std::nth_element(c.begin(), c.begin() + static_cast<std::ptrdiff_t>(k), c.end());
    return static_cast<double>(c[k]);
  }
};

Vec3 pos(const Transform& world, std::span<const Transform> model, BoneIndex b) {
  return transform_point(world, model[static_cast<std::size_t>(b)].translation);
}

/// World rotation of a bone relative to its bind orientation (maps bind-pose directions to now).
Quat delta_rot(const Skeleton& s, const Transform& world, std::span<const Transform> model, BoneIndex b) {
  const auto i = static_cast<std::size_t>(b);
  return normalize(world.rotation * model[i].rotation * conjugate(s.bind_model()[i].rotation));
}

float seg_point_distance(Vec3 a, Vec3 b, Vec3 p) {
  const Vec3 ab = b - a;
  const float t = saturate(dot(p - a, ab) / std::max(dot(ab, ab), 1e-12f));
  return distance(a + ab * t, p);
}

/// Distance between segment [a,b] and the infinite line through `o` along unit `d`.
float seg_line_distance(Vec3 a, Vec3 b, Vec3 o, Vec3 d) {
  float best = 1e9f;
  for (int i = 0; i <= 32; ++i) {
    const Vec3 p = lerp(a, b, static_cast<float>(i) / 32.0f);
    best = std::min(best, length(reject(p - o, d)));
  }
  return best;
}

/// Signed hinge flexion and off-hinge (sideways) bend of `bone` relative to its parent, in
/// degrees, measured against the bind pose. `flex_axis` and `side_axis` are model-space axes of
/// the bind pose.
std::pair<double, double> hinge_angles(const Skeleton& s, std::span<const Transform> local, BoneIndex bone, Vec3 flex_axis,
                                       Vec3 side_axis) {
  const auto i = static_cast<std::size_t>(bone);
  const Quat q = normalize(conjugate(s.bind_local()[i].rotation) * local[i].rotation);
  // Express the relative rotation's axis in bind model space.
  const Vec3 axis_local{q.x, q.y, q.z};
  const float sin_half = length(axis_local);
  if (sin_half < 1e-6f) return {0.0, 0.0};
  const float ang = 2.0f * std::atan2(sin_half, std::fabs(q.w)) * (q.w < 0.0f ? -1.0f : 1.0f);
  const Vec3 axis_model = rotate(s.bind_model()[i].rotation, axis_local / sin_half);
  return {static_cast<double>(ang * dot(axis_model, flex_axis)) * kRadToDeg,
          std::fabs(static_cast<double>(ang * dot(axis_model, side_axis))) * kRadToDeg};
}

/// Bend (swing) and twist of `bone` relative to its parent and the bind pose, in degrees; the
/// twist axis is the bone's own direction in its bind frame (local +Y on bone-aligned rigs).
std::pair<double, double> swing_twist_deg(const Skeleton& s, std::span<const Transform> local, BoneIndex bone) {
  const auto i = static_cast<std::size_t>(bone);
  const Quat q = normalize(conjugate(s.bind_local()[i].rotation) * local[i].rotation);
  Quat swing, twist;
  swing_twist(q, Vec3::unit_y(), swing, twist);
  return {static_cast<double>(angle(swing)) * kRadToDeg, static_cast<double>(angle(twist)) * kRadToDeg};
}

/// Angle (degrees) between two bones' current relative orientation and their bind relation.
double relative_bend(const Skeleton& s, std::span<const Transform> model, BoneIndex a, BoneIndex b) {
  const auto ia = static_cast<std::size_t>(a), ib = static_cast<std::size_t>(b);
  const Quat bind_rel = conjugate(s.bind_model()[ia].rotation) * s.bind_model()[ib].rotation;
  const Quat now_rel = conjugate(model[ia].rotation) * model[ib].rotation;
  return static_cast<double>(angle(conjugate(bind_rel) * now_rel)) * kRadToDeg;
}

// ---- feet --------------------------------------------------------------------------------------

struct FeetScenario {
  const char* name;
  const proc::HeightfieldGround* ground;
  float speed;
  float yaw;
  Vec3 start;
  float distance;
  bool placement = true;  // false = negative control: no foot placement at all
};

void run_feet(const Skeleton& s, const anim::AnimationClip& walk, const anim::AnimationClip& run, const FeetScenario& sc) {
  auto b = [&](const char* n) { return s.find(n); };
  anim::BlendSpace1D blend;
  blend.add(&walk, 1.4f);
  blend.add(&run, 3.5f);
  blend.set_parameter(sc.speed);

  const char* side[2] = {"l", "r"};
  BoneIndex hip[2], knee[2], ankle[2], ball[2], toe[2];
  for (int f = 0; f < 2; ++f) {
    hip[f] = b((std::string("thigh_") + side[f]).c_str());
    knee[f] = b((std::string("calf_") + side[f]).c_str());
    ankle[f] = b((std::string("foot_") + side[f]).c_str());
    ball[f] = b((std::string("ball_") + side[f]).c_str());
    toe[f] = b((std::string("toe_") + side[f]).c_str());
  }
  const float ankle_h = s.bind_model()[static_cast<std::size_t>(ankle[0])].translation.y;
  const float ball_h = s.bind_model()[static_cast<std::size_t>(ball[0])].translation.y;
  const float leg_len = distance(s.bind_model()[static_cast<std::size_t>(hip[0])].translation,
                                 s.bind_model()[static_cast<std::size_t>(knee[0])].translation) +
                        distance(s.bind_model()[static_cast<std::size_t>(knee[0])].translation,
                                 s.bind_model()[static_cast<std::size_t>(ankle[0])].translation);

  std::vector<Transform> local(s.bone_count()), model(s.bone_count());
  // Contact reference from the animation itself: the lowest ankle and ball heights over a cycle.
  float ankle_min[2] = {1e9f, 1e9f}, ball_min[2] = {1e9f, 1e9f};
  for (int i = 0; i < 240; ++i) {
    blend.advance(kDt);
    blend.evaluate(s, local);
    local_to_model(s, local, model);
    for (int f = 0; f < 2; ++f) {
      ankle_min[f] = std::min(ankle_min[f], model[static_cast<std::size_t>(ankle[f])].translation.y);
      ball_min[f] = std::min(ball_min[f], model[static_cast<std::size_t>(ball[f])].translation.y);
    }
  }

  std::vector<proc::LegSetup> legs;
  for (int f = 0; f < 2; ++f) legs.push_back({hip[f], knee[f], ankle[f], ankle_h, Vec3::unit_z()});
  proc::FootPlacement feet(b("pelvis"), legs, sc.ground);
  proc::BalanceModifier balance(s, b("pelvis"), {ankle[0], ball[0], ankle[1], ball[1]}, legs);
  ModifierPipeline pipe;
  if (sc.placement) {
    pipe.add(&balance);
    pipe.add(&feet);
  }

  proc::LocomotionController ctrl;
  const Vec3 dir{std::sin(sc.yaw), 0.0f, std::cos(sc.yaw)};
  ctrl.teleport(sc.start, sc.yaw);
  ctrl.velocity = dir * sc.speed;

  Stats skate, gap_abs, float_m, pen_m, pelvis_acc, fwd_slip, stance_speed;
  float prev_pre_ankle_z[2] = {1e9f, 1e9f}, prev_pre_ball_z[2] = {1e9f, 1e9f};
  int swing_pen = 0, straight = 0, frames = 0, planted_frames = 0;
  double worst_pen_any = 0.0;
  int prev_kind[2] = {0, 0};  // 0 air, 1 heel, 2 ball
  Vec3 prev_point[2];
  float pelvis_y[3] = {0, 0, 0};
  const int n = static_cast<int>(sc.distance / sc.speed / kDt);
  for (int i = 0; i < n; ++i) {
    ctrl.update(dir * sc.speed, sc.yaw, kDt);
    Transform world = ctrl.root();
    world.translation.y = sc.ground->height(world.translation.x, world.translation.z);
    blend.advance(kDt);
    blend.evaluate(s, local);
    local_to_model(s, local, model);
    // Contact comes from the animation alone: the heel or ball is near its lowest height AND is
    // moving backwards relative to the body (stance), not forwards (swing).
    int kind[2];
    for (int f = 0; f < 2; ++f) {
      const Vec3 a = model[static_cast<std::size_t>(ankle[f])].translation;
      const Vec3 bl = model[static_cast<std::size_t>(ball[f])].translation;
      const bool heel_down = a.y < ankle_min[f] + 0.01f && a.z < prev_pre_ankle_z[f];
      const bool ball_down = bl.y < ball_min[f] + 0.005f && bl.z < prev_pre_ball_z[f];
      kind[f] = ball_down ? 2 : (heel_down ? 1 : 0);
      if (kind[f] != 0 && i >= 20) stance_speed.add((kind[f] == 2 ? prev_pre_ball_z[f] - bl.z : prev_pre_ankle_z[f] - a.z) / kDt);
      prev_pre_ankle_z[f] = a.z;
      prev_pre_ball_z[f] = bl.z;
    }
    PoseContext ctx{&s, local, model, world, kDt};
    pipe.run(ctx);
    if (i < 20) {  // let springs settle after the teleport
      for (int f = 0; f < 2; ++f) prev_kind[f] = 0;
      continue;
    }
    ++frames;
    for (int f = 0; f < 2; ++f) {
      const Vec3 heel = pos(world, model, ankle[f]) + rotate(delta_rot(s, world, model, ankle[f]), Vec3{0, -ankle_h, 0});
      const Vec3 ballp = pos(world, model, ball[f]) + rotate(delta_rot(s, world, model, ball[f]), Vec3{0, -ball_h, 0});
      const Vec3 toep = pos(world, model, toe[f]) + rotate(delta_rot(s, world, model, toe[f]), Vec3{0, -ball_h, 0});
      auto gap = [&](Vec3 p) { return p.y - sc.ground->height(p.x, p.z); };
      worst_pen_any = std::max(worst_pen_any, static_cast<double>(-std::min({gap(heel), gap(ballp), gap(toep)})));
      if (kind[f] != 0) {
        ++planted_frames;
        const Vec3 p = kind[f] == 2 ? ballp : heel;
        const float g = gap(p);
        gap_abs.add(std::fabs(g));
        if (g > 0.0f) float_m.add(g);
        if (g < 0.0f) pen_m.add(-g);
        if (prev_kind[f] == kind[f]) {
          const Vec3 d = p - prev_point[f];
          skate.add(length(Vec3{d.x, 0.0f, d.z}) / kDt);
          fwd_slip.add(dot(d, dir) / kDt);
        }
        prev_point[f] = p;
      } else if (std::min({gap(heel), gap(ballp), gap(toep)}) < -0.01f) {
        ++swing_pen;
      }
      prev_kind[f] = kind[f];
      if (distance(pos(world, model, hip[f]), pos(world, model, ankle[f])) > 0.995f * leg_len) ++straight;
    }
    pelvis_y[0] = pelvis_y[1];
    pelvis_y[1] = pelvis_y[2];
    pelvis_y[2] = pos(world, model, b("pelvis")).y;
    if (frames >= 3) pelvis_acc.add(std::fabs(pelvis_y[2] - 2.0f * pelvis_y[1] + pelvis_y[0]) / (kDt * kDt));
  }
  const std::string k = std::string("feet_") + sc.name + "_";
  std::printf("  %-22s skate %5.1f / %5.1f cm/s (mean/p95)  gap %4.1f / %4.1f cm  float max %4.1f  sink max %4.1f cm"
              "  swing-through %3d  straight-leg %3d  pelvis acc max %5.1f m/s2  planted %2.0f%%  clip stance %.2f..%.2f m/s\n",
              sc.name, skate.mean() * 100, skate.p95() * 100, gap_abs.mean() * 100, gap_abs.p95() * 100, float_m.max() * 100,
              pen_m.max() * 100, swing_pen, straight, pelvis_acc.max(),
              100.0 * planted_frames / std::max(1, 2 * frames), stance_speed.mean(), stance_speed.max());
  record(k + "skate_mean_cm_s", skate.mean() * 100);
  record(k + "skate_p95_cm_s", skate.p95() * 100);
  record(k + "forward_slip_mean_cm_s", fwd_slip.mean() * 100);
  record(k + "clip_stance_speed_mean_m_s", stance_speed.mean());
  record(k + "clip_stance_speed_max_m_s", stance_speed.max());
  record(k + "gap_mean_cm", gap_abs.mean() * 100);
  record(k + "gap_p95_cm", gap_abs.p95() * 100);
  record(k + "float_max_cm", float_m.max() * 100);
  record(k + "sink_max_cm", pen_m.max() * 100);
  record(k + "penetration_any_max_cm", worst_pen_any * 100);
  record(k + "swing_through_ground_frames", swing_pen);
  record(k + "straight_leg_frames", straight);
  record(k + "pelvis_acc_max", pelvis_acc.max());
  record(k + "frames", frames);
}

// ---- hands -------------------------------------------------------------------------------------

void run_hand(const Skeleton& s, const anim::AnimationClip& idle, const char* name, float radius, Vec3 handle_pos, Vec3 axis) {
  auto b = [&](const char* n) { return s.find(n); };
  const auto bind = s.bind_model();
  const BoneIndex hand = b("hand_r");
  // Palm on the skin, between the wrist and the finger bases; +Z out of the back of the hand,
  // +Y across the palm (where a held handle runs). Bind pose: fingers along -X, palm down.
  const Transform palm_model{from_basis({-1, 0, 0}, {0, 0, 1}, {0, 1, 0}), {-0.77f, 1.435f, 0.0f}, Vec3::one()};
  interact::ArmSetup right{b("upperarm_r"), b("lowerarm_r"), hand, to_local(bind[static_cast<std::size_t>(hand)], palm_model), {}};
  const char* finger_names[3] = {"thumb", "index", "middle"};
  std::vector<std::vector<BoneIndex>> finger_bones;
  for (const char* f : finger_names) {
    std::vector<BoneIndex> chain;
    for (int k = 1; k <= 4; ++k) chain.push_back(b((std::string(f) + "_0" + std::to_string(k) + "_r").c_str()));
    const Vec3 d = normalize(bind[static_cast<std::size_t>(chain[3])].translation - bind[static_cast<std::size_t>(chain[0])].translation);
    right.fingers.push_back(interact::FingerChain::make(s, chain, normalize(cross(d, Vec3{0, -1, 0}))));
    finger_bones.push_back(chain);
  }
  interact::GripController grip({}, right);
  ModifierPipeline pipe;
  pipe.add(&grip);
  anim::ClipPlayer player(&idle);

  interact::CylinderHandle handle;
  handle.radius = radius;
  handle.half_length = 0.12f;
  const Transform object{from_to(Vec3::unit_y(), axis), handle_pos, Vec3::one()};

  std::vector<Transform> local(s.bone_count()), model(s.bone_count());
  const Transform world;
  Stats acc, pos_err, rot_err, wrist, forearm_twist;
  double reach_short = 0.0;
  double max_pen = 0.0, palm_pen = 0.0, thumb_sep = 0.0;
  int touching = 0;
  Vec3 prev_p, prev_v;
  const int grab_at = 30, release_at = 120, end = 160;
  for (int i = 0; i < end; ++i) {
    player.advance(kDt);
    player.evaluate(s, local);
    local_to_model(s, local, model);
    if (i == grab_at) {
      const Vec3 palm_now = transform_point(model[static_cast<std::size_t>(hand)], right.palm.translation);
      interact::GripTarget t;
      t.object = object;
      t.grip = to_local(object, interact::grip_on_cylinder(handle, object, palm_now));
      t.handle = handle;
      grip.grab(interact::Hand::Right, t, 0.3f);
    }
    if (i == release_at) grip.release(interact::Hand::Right, 0.3f);
    PoseContext ctx{&s, local, model, world, kDt};
    pipe.run(ctx);
    const Transform palm_world = model[static_cast<std::size_t>(hand)] * right.palm;
    const Vec3 v = (palm_world.translation - prev_p) / kDt;
    if (i > 2) acc.add(length(v - prev_v) / kDt);
    prev_v = v;
    prev_p = palm_world.translation;
    const auto [bend, twist] = swing_twist_deg(s, local, hand);
    wrist.add(static_cast<float>(bend));
    forearm_twist.add(static_cast<float>(twist));
    if (i == release_at - 1) {  // fully held
      const Transform& goal = grip.palm_goal(interact::Hand::Right);
      // How far the wrist would have to be beyond the arm's length to put the palm on the goal.
      const Vec3 wrist_goal = (goal * inverse(right.palm)).translation;
      const float arm = distance(s.bind_model()[static_cast<std::size_t>(b("upperarm_r"))].translation,
                                 s.bind_model()[static_cast<std::size_t>(b("lowerarm_r"))].translation) +
                        distance(s.bind_model()[static_cast<std::size_t>(b("lowerarm_r"))].translation,
                                 s.bind_model()[static_cast<std::size_t>(hand)].translation);
      reach_short = static_cast<double>(distance(model[static_cast<std::size_t>(b("upperarm_r"))].translation, wrist_goal) - arm);
      pos_err.add(distance(goal.translation, palm_world.translation));
      rot_err.add(static_cast<float>(static_cast<double>(angle(conjugate(goal.rotation) * palm_world.rotation)) * kRadToDeg));
      const Vec3 o = object.translation, d = normalize(axis);
      Vec3 radial[3];
      for (std::size_t f = 0; f < finger_bones.size(); ++f) {
        double closest = 1e9;
        for (int k = 0; k < 3; ++k) {
          const Vec3 a = model[static_cast<std::size_t>(finger_bones[f][static_cast<std::size_t>(k)])].translation;
          const Vec3 c = model[static_cast<std::size_t>(finger_bones[f][static_cast<std::size_t>(k + 1)])].translation;
          const float finger_radius = 0.010f - 0.001f * static_cast<float>(k);
          const float surface_gap = seg_line_distance(a, c, o, d) - radius - finger_radius;
          max_pen = std::max(max_pen, static_cast<double>(-surface_gap));
          closest = std::min(closest, static_cast<double>(surface_gap));
        }
        if (closest < 0.003) ++touching;
        const Vec3 tip = model[static_cast<std::size_t>(finger_bones[f][3])].translation;
        radial[f] = normalize(reject(tip - o, d));
      }
      thumb_sep = static_cast<double>(safe_acos(dot(radial[0], radial[1]))) * kRadToDeg;
      // Palm skin vs handle surface (palm frame origin is on the skin).
      palm_pen = static_cast<double>(radius - length(reject(palm_world.translation - o, d)));
    }
  }
  const std::string k = std::string("hand_") + name + "_";
  std::printf("  %-22s palm err %4.1f mm / %4.1f deg  finger sink max %4.1f mm  palm sink %4.1f mm  fingers touching %d/3"
              "  thumb-index angle %5.1f deg  wrist bend max %5.1f deg  forearm twist max %5.1f deg  goal beyond reach %5.1f mm"
              "  hand acc max %5.1f m/s2\n",
              name, pos_err.max() * 1000, rot_err.max(), max_pen * 1000, palm_pen * 1000, touching, thumb_sep, wrist.max(),
              forearm_twist.max(), reach_short * 1000, acc.max());
  record(k + "palm_error_mm", pos_err.max() * 1000);
  record(k + "palm_rot_error_deg", rot_err.max());
  record(k + "finger_penetration_max_mm", max_pen * 1000);
  record(k + "palm_penetration_mm", palm_pen * 1000);
  record(k + "fingers_touching", touching);
  record(k + "thumb_index_separation_deg", thumb_sep);
  record(k + "wrist_bend_max_deg", wrist.max());
  record(k + "forearm_twist_max_deg", forearm_twist.max());
  record(k + "goal_beyond_reach_mm", reach_short * 1000);
  record(k + "hand_acc_max", acc.max());
}

// ---- physical animation ------------------------------------------------------------------------

BoneMask body_mask(const Skeleton& s) {
  BoneMask m = BoneMask::subtree(s, s.find("pelvis"));
  for (std::size_t i = 0; i < s.bone_count(); ++i) {
    const std::string& n = s.name(static_cast<BoneIndex>(i));
    for (const char* skip : {"thumb", "index", "middle", "_end"}) {
      if (n.find(skip) != std::string::npos) m.set(static_cast<BoneIndex>(i), 0.0f);
    }
  }
  return m;
}

struct BodyCheck {
  Stats knee_hyper, knee_side, elbow_hyper, elbow_side, neck, trunk, limb_in_torso;
  int legs_crossed = 0;
  void sample(const Skeleton& s, std::span<const Transform> local, std::span<const Transform> model) {
    auto b = [&](const char* n) { return s.find(n); };
    for (const char* knee : {"calf_l", "calf_r"}) {
      const auto [flex, side] = hinge_angles(s, local, b(knee), Vec3::unit_x(), Vec3::unit_z());
      knee_hyper.add(static_cast<float>(std::max(0.0, -flex)));
      knee_side.add(static_cast<float>(side));
    }
    const std::pair<const char*, Vec3> elbows[2] = {{"lowerarm_l", Vec3{0, -1, 0}}, {"lowerarm_r", Vec3{0, 1, 0}}};
    for (const auto& [elbow, axis] : elbows) {
      const auto [flex, side] = hinge_angles(s, local, b(elbow), axis, Vec3::unit_z());
      elbow_hyper.add(static_cast<float>(std::max(0.0, -flex)));
      elbow_side.add(static_cast<float>(side));
    }
    neck.add(static_cast<float>(relative_bend(s, model, b("spine_03"), b("head"))));
    trunk.add(static_cast<float>(relative_bend(s, model, b("pelvis"), b("spine_03"))));
    const Vec3 t0 = model[static_cast<std::size_t>(b("pelvis"))].translation;
    const Vec3 t1 = model[static_cast<std::size_t>(b("spine_03"))].translation;
    float worst = 0.0f;
    for (const char* limb : {"hand_l", "hand_r", "lowerarm_l", "lowerarm_r"}) {
      const float d = seg_point_distance(t0, t1, model[static_cast<std::size_t>(b(limb))].translation);
      worst = std::max(worst, 0.12f + 0.04f - d);  // torso radius + forearm radius
    }
    limb_in_torso.add(worst);
    if (distance(model[static_cast<std::size_t>(b("calf_l"))].translation, model[static_cast<std::size_t>(b("calf_r"))].translation) < 0.09f ||
        distance(model[static_cast<std::size_t>(b("foot_l"))].translation, model[static_cast<std::size_t>(b("foot_r"))].translation) < 0.08f) {
      ++legs_crossed;
    }
  }
};

void report_body(const std::string& k, const BodyCheck& c) {
  std::printf("    joints: knee backwards max %5.1f deg, knee sideways max %5.1f, elbow backwards max %5.1f, elbow sideways max %5.1f,"
              " neck bend max %5.1f, trunk fold max %5.1f; arm inside torso max %4.1f cm; legs crossed %d frames\n",
              c.knee_hyper.max(), c.knee_side.max(), c.elbow_hyper.max(), c.elbow_side.max(), c.neck.max(), c.trunk.max(),
              c.limb_in_torso.max() * 100, c.legs_crossed);
  record(k + "knee_hyperextension_max_deg", c.knee_hyper.max());
  record(k + "knee_sideways_max_deg", c.knee_side.max());
  record(k + "elbow_hyperextension_max_deg", c.elbow_hyper.max());
  record(k + "elbow_sideways_max_deg", c.elbow_side.max());
  record(k + "neck_bend_max_deg", c.neck.max());
  record(k + "trunk_fold_max_deg", c.trunk.max());
  record(k + "arm_inside_torso_max_cm", c.limb_in_torso.max() * 100);
  record(k + "legs_crossed_frames", c.legs_crossed);
}

/// Largest per-frame bone rotation change in degrees (pops show up as spikes).
double max_rotation_step(std::span<const Transform> a, std::span<const Transform> b) {
  double worst = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) worst = std::max(worst, static_cast<double>(angle(conjugate(a[i].rotation) * b[i].rotation)));
  return worst * kRadToDeg;
}

void run_collapse(const Skeleton& s, const anim::AnimationClip& idle) {
  auto b = [&](const char* n) { return s.find(n); };
  const proc::PlaneGround ground;
  phys::PhysicalAnimation physics(s, body_mask(s), proc::default_masses(s));
  physics.ground = &ground;
  if (g_ragdoll_radius > 0.0f) physics.ragdoll.settings.particle_radius = g_ragdoll_radius;
  ModifierPipeline pipe;
  pipe.add(&physics);
  anim::ClipPlayer player(&idle);
  std::vector<Transform> local(s.bone_count()), model(s.bone_count()), prev(s.bone_count());
  const Transform world;
  BodyCheck body;
  double pop_limp = 0.0, pop_typical = 0.0, head_impact = -1.0, settle_time = -1.0, jitter = 0.0;
  double recovery_spin = 0.0, recovery_time = -1.0, pelvis_before = 0.0, pelvis_after = 0.0;
  std::string pop_bone;
  const int limp_at = 30, recover_at = 330, end = 420;
  int calm_frames = 0;
  for (int i = 0; i < end; ++i) {
    if (i == limp_at) physics.go_limp(true);
    if (i == recover_at) {
      pelvis_before = static_cast<double>(model[static_cast<std::size_t>(b("pelvis"))].translation.y);
      physics.go_limp(false);
    }
    player.advance(kDt);
    player.evaluate(s, local);
    local_to_model(s, local, model);
    PoseContext ctx{&s, local, model, world, kDt};
    pipe.run(ctx);
    if (i > 0) {
      const double step = max_rotation_step(prev, model);
      if (i == limp_at || i == limp_at + 1) {
        if (step > pop_limp) {
          pop_limp = step;
          std::size_t worst = 0;
          double wa = 0.0;
          for (std::size_t j = 0; j < model.size(); ++j) {
            const double a = static_cast<double>(angle(conjugate(prev[j].rotation) * model[j].rotation));
            if (a > wa) { wa = a; worst = j; }
          }
          pop_bone = s.name(static_cast<BoneIndex>(worst));
        }
      }
      if (i > 5 && i < limp_at) pop_typical = std::max(pop_typical, step);
      if (i >= recover_at) recovery_spin = std::max(recovery_spin, step / static_cast<double>(kDt));
    }
    std::copy(model.begin(), model.end(), prev.begin());
    if (i > limp_at && i < recover_at) {
      body.sample(s, local, model);
      float vmax = 0.0f;
      for (const phys::RagdollParticle& p : physics.ragdoll.particles()) vmax = std::max(vmax, length(p.v));
      const int hp = physics.ragdoll.particle_index(b("head"));
      if (head_impact < 0.0 && hp >= 0) {
        const phys::RagdollParticle& h = physics.ragdoll.particles()[static_cast<std::size_t>(hp)];
        if (h.x.y < 0.15f) head_impact = static_cast<double>(length(h.v));
      }
      calm_frames = vmax < 0.05f ? calm_frames + 1 : 0;
      if (settle_time < 0.0 && calm_frames == 30) settle_time = static_cast<double>(i - limp_at - 29) * static_cast<double>(kDt);
      if (i >= recover_at - 60) jitter = std::max(jitter, static_cast<double>(vmax));
    }
    if (i > recover_at && recovery_time < 0.0) {
      float wmax = 0.0f;
      for (const phys::RagdollParticle& p : physics.ragdoll.particles()) wmax = std::max(wmax, p.weight);
      if (wmax < 0.01f) recovery_time = static_cast<double>(i - recover_at) * static_cast<double>(kDt);
    }
  }
  pelvis_after = static_cast<double>(model[static_cast<std::size_t>(b("pelvis"))].translation.y);
  std::printf("  %-22s settles after %4.2f s, rest jitter %5.1f mm/s, head hits ground at %4.1f m/s, pop at go-limp %5.1f deg/frame"
              " (idle %4.1f, worst bone %s)\n",
              "collapse (go limp)", settle_time, jitter * 1000, head_impact, pop_limp, pop_typical, pop_bone.c_str());
  report_body("ragdoll_collapse_", body);
  std::printf("  %-22s pelvis %4.2f m -> %4.2f m in %4.2f s, peak bone spin %6.0f deg/s (no get-up: snaps back to the animation)\n",
              "recover (limp off)", pelvis_before, pelvis_after, recovery_time, recovery_spin);
  record("ragdoll_settle_s", settle_time);
  record("ragdoll_rest_jitter_mm_s", jitter * 1000);
  record("ragdoll_head_impact_m_s", head_impact);
  record("ragdoll_pop_at_limp_deg_per_frame", pop_limp);
  record("ragdoll_recovery_s", recovery_time);
  record("ragdoll_recovery_peak_spin_deg_s", recovery_spin);
  record("ragdoll_recovery_pelvis_rise_m", pelvis_after - pelvis_before);
}

void run_shove(const Skeleton& s, const anim::AnimationClip& idle, float impulse) {
  auto b = [&](const char* n) { return s.find(n); };
  const proc::PlaneGround ground;
  const std::vector<float> masses = proc::default_masses(s);
  phys::PhysicalAnimation physics(s, body_mask(s), masses);
  physics.ground = &ground;
  ModifierPipeline pipe;
  pipe.add(&physics);
  anim::ClipPlayer player(&idle);
  std::vector<Transform> local(s.bone_count()), model(s.bone_count());
  const Transform world;
  BodyCheck body;
  double lean = 0.0, foot_move = 0.0, outside_max = 0.0;
  int outside_frames = 0;
  Vec3 feet0[2];
  const BoneIndex feet_b[2] = {b("foot_l"), b("foot_r")};
  for (int i = 0; i < 180; ++i) {
    if (i == 30) physics.hit(b("spine_03"), {0.0f, 0.0f, -impulse}, 1.0f, 2, 1.0f);
    player.advance(kDt);
    player.evaluate(s, local);
    local_to_model(s, local, model);
    PoseContext ctx{&s, local, model, world, kDt};
    pipe.run(ctx);
    if (i == 29) {
      for (int f = 0; f < 2; ++f) feet0[f] = model[static_cast<std::size_t>(feet_b[f])].translation;
    }
    if (i < 30) continue;
    body.sample(s, local, model);
    const Vec3 up = normalize(model[static_cast<std::size_t>(b("spine_03"))].translation - model[static_cast<std::size_t>(b("pelvis"))].translation);
    lean = std::max(lean, static_cast<double>(safe_acos(up.y)) * kRadToDeg);
    for (int f = 0; f < 2; ++f) {
      foot_move = std::max(foot_move, static_cast<double>(distance(feet0[f], model[static_cast<std::size_t>(feet_b[f])].translation)));
    }
    // Centre of mass against the feet's footprint (heel to toe, outer edges).
    Vec3 com;
    float m = 0.0f;
    for (std::size_t j = 0; j < s.bone_count(); ++j) {
      com = com + model[j].translation * masses[j];
      m += masses[j];
    }
    com = com / m;
    float zmin = 1e9f, zmax = -1e9f, xmin = 1e9f, xmax = -1e9f;
    for (const char* n : {"foot_l", "toe_l", "foot_r", "toe_r"}) {
      const Vec3 p = model[static_cast<std::size_t>(b(n))].translation;
      zmin = std::min(zmin, p.z - (n[0] == 'f' ? 0.04f : 0.0f));
      zmax = std::max(zmax, p.z);
      xmin = std::min(xmin, p.x - 0.05f);
      xmax = std::max(xmax, p.x + 0.05f);
    }
    const float out = std::max({zmin - com.z, com.z - zmax, xmin - com.x, com.x - xmax, 0.0f});
    if (out > 0.0f) ++outside_frames;
    outside_max = std::max(outside_max, static_cast<double>(out));
  }
  const std::string k = "shove_" + std::to_string(static_cast<int>(impulse)) + "_";
  std::printf("  shove %2.0f N*s at chest   upper body bends %5.1f deg, centre of mass outside the feet for %3d frames (max %4.1f cm),"
              " feet move %4.1f cm, steps taken 0\n",
              static_cast<double>(impulse), lean, outside_frames, outside_max * 100, foot_move * 100);
  report_body(k, body);
  record(k + "upper_body_bend_deg", lean);
  record(k + "com_outside_support_frames", outside_frames);
  record(k + "com_outside_support_max_cm", outside_max * 100);
  record(k + "foot_displacement_cm", foot_move * 100);
}

}  // namespace

int main(int argc, char** argv) {
  std::string json_path;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--json" && i + 1 < argc) json_path = argv[++i];
    if (std::string(argv[i]) == "--ragdoll-radius" && i + 1 < argc) g_ragdoll_radius = static_cast<float>(std::atof(argv[++i]));
  }
  const Skeleton s = rigs::humanoid(rigs::BindStyle::BoneAligned);
  const anim::AnimationClip walk = rigs::locomotion_clip(s, rigs::walk_params());
  const anim::AnimationClip run = rigs::locomotion_clip(s, rigs::run_params());
  const anim::AnimationClip idle = rigs::idle_clip(s);

  const auto flat = proc::HeightfieldGround::slope(0.0f);
  const auto slope = proc::HeightfieldGround::slope(deg_to_rad(15.0f));
  const auto stairs = proc::HeightfieldGround::stairs(0.15f, 0.30f, 12);
  const auto bumps = proc::HeightfieldGround::bumps(0.05f, 2.0f, 3);

  {
    // Controls for the joint measures: known rotations must read back with the right sign.
    std::printf("METRIC CHECKS\n");
    auto bend_calf = [&](Vec3 axis_model, float deg) {
      std::vector<Transform> local(s.bind_local().begin(), s.bind_local().end());
      const auto c = static_cast<std::size_t>(s.find("calf_l"));
      const Vec3 axis_local = rotate(conjugate(s.bind_model()[c].rotation), axis_model);
      local[c].rotation = s.bind_local()[c].rotation * from_axis_angle(axis_local, deg_to_rad(deg));
      return hinge_angles(s, local, s.find("calf_l"), Vec3::unit_x(), Vec3::unit_z());
    };
    const auto flex = bend_calf(Vec3::unit_x(), 30.0f), hyper = bend_calf(Vec3::unit_x(), -30.0f), side = bend_calf(Vec3::unit_z(), 30.0f);
    std::printf("  knee +30 about X -> flex %+.1f side %.1f | -30 -> flex %+.1f | +30 about Z -> flex %+.1f side %.1f\n", flex.first,
                flex.second, hyper.first, side.first, side.second);
    const bool ok = std::fabs(flex.first - 30.0) < 0.5 && std::fabs(hyper.first + 30.0) < 0.5 && std::fabs(side.second - 30.0) < 0.5 &&
                    std::fabs(side.first) < 0.5;
    anim::ClipPlayer walker(&walk);
    std::vector<Transform> local(s.bone_count());
    double kmin = 1e9, kmax = -1e9;
    for (int i = 0; i < 120; ++i) {
      walker.advance(kDt);
      walker.evaluate(s, local);
      const double k = hinge_angles(s, local, s.find("calf_l"), Vec3::unit_x(), Vec3::unit_z()).first;
      kmin = std::min(kmin, k);
      kmax = std::max(kmax, k);
    }
    std::printf("  walk clip knee flexion range %+.1f .. %+.1f deg (a walk bends the knee forwards, never backwards)\n", kmin, kmax);
    std::printf("  %s\n\n", ok && kmin > -1.0 && kmax > 20.0 ? "metric checks passed" : "METRIC CHECKS FAILED");
    if (!(ok && kmin > -1.0 && kmax > 20.0)) return 1;
  }
  std::printf("FEET (walk 1.4 m/s unless noted; skate = horizontal motion of a planted heel/ball)\n");
  const FeetScenario feet[] = {
      {"flat", &flat, 1.4f, 0.0f, {0, 0, -1.5f}, 6.0f},
      {"flat_slow_1.0", &flat, 1.0f, 0.0f, {0, 0, -1.5f}, 6.0f},
      {"flat_fast_2.0", &flat, 2.0f, 0.0f, {0, 0, -1.5f}, 6.0f},
      {"flat_run_3.5", &flat, 3.5f, 0.0f, {0, 0, -1.5f}, 8.0f},
      {"slope15_up", &slope, 1.4f, 0.0f, {0, 0, -1.5f}, 5.0f},
      {"slope15_across", &slope, 1.4f, kHalfPi, {-2.5f, 0, 0.5f}, 5.0f},
      {"stairs_up", &stairs, 1.4f, 0.0f, {0, 0, -1.0f}, 5.0f},
      {"stairs_down", &stairs, 1.4f, kPi, {0, 0, 4.0f}, 5.0f},
      {"bumps", &bumps, 1.4f, 0.0f, {0, 0, -2.0f}, 6.0f},
      {"stairs_up_NO_IK", &stairs, 1.4f, 0.0f, {0, 0, -1.0f}, 5.0f, false},
  };
  for (const FeetScenario& sc : feet) run_feet(s, walk, run, sc);

  std::printf("\nHANDS (idle, right hand grabs a handle over 0.3 s, holds 1.5 s, releases)\n");
  run_hand(s, idle, "bar_30mm_vertical", 0.015f, {-0.45f, 1.15f, 0.30f}, Vec3::unit_y());
  run_hand(s, idle, "bar_60mm_vertical", 0.030f, {-0.45f, 1.15f, 0.30f}, Vec3::unit_y());
  run_hand(s, idle, "rail_40mm_horizontal", 0.020f, {-0.40f, 1.05f, 0.35f}, Vec3::unit_x());

  std::printf("\nPHYSICAL ANIMATION\n");
  run_collapse(s, idle);
  run_shove(s, idle, 25.0f);
  run_shove(s, idle, 60.0f);

  if (!json_path.empty()) {
    std::ofstream out(json_path);
    out << "{\n";
    for (std::size_t i = 0; i < g_records.size(); ++i) {
      char num[64];
      std::snprintf(num, sizeof num, "%.4g", g_records[i].second);
      out << "  \"" << g_records[i].first << "\": " << num << (i + 1 < g_records.size() ? ",\n" : "\n");
    }
    out << "}\n";
    std::printf("\nwrote %s\n", json_path.c_str());
  }
  return 0;
}
