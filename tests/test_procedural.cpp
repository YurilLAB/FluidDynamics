#include <algorithm>
#include <cmath>
#include <cstring>

#include "fd/io/test_rigs.hpp"
#include "fd/procedural/aim.hpp"
#include "fd/procedural/balance.hpp"
#include "fd/procedural/foot_placement.hpp"
#include "fd/procedural/locomotion.hpp"
#include "fd/procedural/spring.hpp"
#include "fd_test.hpp"
#include "test_util.hpp"

using namespace fd;
using namespace fd::proc;

namespace {

struct Character {
  Skeleton s;
  Pose anim;  // the "animation output" fed to the pipeline each frame
  Pose pose;
  std::vector<Transform> model;
  Transform world;
  explicit Character(Skeleton sk, Transform w = Transform::identity())
      : s(std::move(sk)), anim(Pose::bind(s)), pose(anim), model(s.bone_count()), world(w) {}
  PoseContext frame(float dt) {
    pose = anim;
    local_to_model(s, pose.local, model);
    return PoseContext{&s, pose.local, model, world, dt};
  }
  BoneIndex b(const char* n) const { return s.find(n); }
  Vec3 wpos(const char* n) const { return transform_point(world, model[static_cast<std::size_t>(s.find(n))].translation); }
  std::vector<LegSetup> legs() const {
    return {{b("thigh_l"), b("calf_l"), b("foot_l"), 0.08f, Vec3::unit_z()},
            {b("thigh_r"), b("calf_r"), b("foot_r"), 0.08f, Vec3::unit_z()}};
  }
};

// Ground that is `left` for x > 0 and `right` for x <= 0 (a ledge under the left foot).
class LedgeGround final : public GroundQuery {
 public:
  float left = 0.0f, right = 0.0f;
  std::optional<GroundHit> raycast(Vec3 o, Vec3 d, float max_distance) const override {
    const float h = o.x > 0.0f ? left : right;
    const float t = (o.y - h) / -d.y;
    if (d.y >= 0.0f || t < 0.0f || t > max_distance) return std::nullopt;
    return GroundHit{{o.x, h, o.z}, Vec3::unit_y(), t};
  }
};

}  // namespace

TEST_CASE("procedural/springs are exact, critically damped and frame-rate independent") {
  float x = 0.0f, v = 0.0f, x2 = 0.0f, v2 = 0.0f;
  spring_damper(x, v, 1.0f, 0.2f, 0.5f);
  for (int i = 0; i < 50; ++i) spring_damper(x2, v2, 1.0f, 0.2f, 0.01f);
  CHECK_NEAR(x, x2, 1e-4f);
  CHECK_NEAR(v, v2, 1e-3f);
  float px = 0.0f, pv = 0.0f, prev = 0.0f;
  bool monotonic = true;
  for (int i = 0; i < 300; ++i) {
    spring_damper(px, pv, 1.0f, 0.1f, 1.0f / 60.0f);
    monotonic = monotonic && px >= prev && px <= 1.0f + 1e-6f;
    prev = px;
  }
  CHECK(monotonic);
  CHECK_NEAR(px, 1.0f, 1e-4f);
  Quat q = Quat::identity();
  Vec3 w;
  const Quat goal = from_axis_angle(normalize(Vec3{1, 2, 3}), 2.5f);
  for (int i = 0; i < 300; ++i) spring_damper(q, w, goal, 0.1f, 1.0f / 60.0f);
  CHECK_QUAT_NEAR(q, goal, 1e-5f);
  Vec3 p1, vel1, acc1, p2, vel2, acc2;
  velocity_spring(p1, vel1, acc1, {3, 0, 1}, 0.3f, 1.2f);
  for (int i = 0; i < 120; ++i) velocity_spring(p2, vel2, acc2, {3, 0, 1}, 0.3f, 0.01f);
  CHECK_VEC_NEAR(p1, p2, 1e-3f);
  CHECK_VEC_NEAR(vel1, vel2, 1e-3f);
}

TEST_CASE("procedural/ground queries") {
  const PlaneGround plane({0, 1, 0}, {0, 1, 0});
  auto hit = plane.raycast({2, 5, 3}, {0, -1, 0}, 10.0f);
  REQUIRE(hit.has_value());
  CHECK_VEC_NEAR(hit->point, (Vec3{2, 1, 3}), 1e-6f);
  CHECK(!plane.raycast({2, 5, 3}, {0, -1, 0}, 3.0f).has_value());
  const auto stairs = HeightfieldGround::stairs(0.15f, 0.3f, 5);
  CHECK_NEAR(stairs.height(0.0f, -1.0f), 0.0f, 1e-6f);
  CHECK_NEAR(stairs.height(0.5f, 0.45f), 0.30f, 1e-6f);
  CHECK_NEAR(stairs.height(0.5f, 7.0f), 0.75f, 1e-6f);
  auto down = stairs.raycast({0.3f, 2.0f, 0.65f}, {0, -1, 0}, 5.0f);
  REQUIRE(down.has_value());
  CHECK_NEAR(down->point.y, 0.45f, 1e-5f);
  const Vec3 diag = normalize(Vec3{0, -1, 1});
  auto slanted = stairs.raycast({0.0f, 1.0f, -0.5f}, diag, 5.0f);
  REQUIRE(slanted.has_value());
  CHECK_NEAR(slanted->point.y, stairs.height(slanted->point.x, slanted->point.z), 1e-4f);
  const auto slope = HeightfieldGround::slope(deg_to_rad(20.0f));
  const Vec3 n = slope.normal(0.0f, 2.0f);
  CHECK_NEAR(safe_acos(n.y), deg_to_rad(20.0f), 1e-3f);
  CHECK(n.z < 0.0f);  // ground rises towards +Z, normal tilts back
}

TEST_CASE("procedural/foot placement leaves flat-ground poses alone") {
  Character c(rigs::humanoid(rigs::BindStyle::BoneAligned));
  const PlaneGround flat;
  FootPlacement fp(c.b("pelvis"), c.legs(), &flat);
  std::vector<Transform> expect(c.s.bone_count());
  local_to_model(c.s, c.anim.local, expect);
  for (int i = 0; i < 30; ++i) {
    PoseContext ctx = c.frame(1.0f / 60.0f);
    fp.apply(ctx);
  }
  CHECK_NEAR(fp.pelvis_offset(), 0.0f, 1e-6f);
  for (std::size_t i = 0; i < expect.size(); ++i) CHECK_VEC_NEAR(c.model[i].translation, expect[i].translation, 2e-4f);
}

TEST_CASE("procedural/foot placement adapts to ledges and holes without popping") {
  for (float drop : {-0.2f, 0.15f}) {
    Character c(rigs::humanoid(rigs::BindStyle::BoneAligned));
    LedgeGround ground;
    FootPlacement fp(c.b("pelvis"), c.legs(), &ground);
    std::vector<Transform> anim_model(c.s.bone_count());
    local_to_model(c.s, c.anim.local, anim_model);
    const float anim_left = anim_model[static_cast<std::size_t>(c.b("foot_l"))].translation.y;
    const float anim_right = anim_model[static_cast<std::size_t>(c.b("foot_r"))].translation.y;
    float prev_left = anim_left, max_step = 0.0f;
    for (int i = 0; i < 120; ++i) {
      if (i == 10) ground.left = drop;  // the ground changes abruptly
      PoseContext ctx = c.frame(1.0f / 60.0f);
      fp.apply(ctx);
      const float y = c.wpos("foot_l").y;
      max_step = std::max(max_step, std::fabs(y - prev_left));
      prev_left = y;
    }
    CHECK_NEAR(c.wpos("foot_l").y, anim_left + drop, 2e-3f);
    CHECK_NEAR(c.wpos("foot_r").y, anim_right, 2e-3f);
    CHECK_NEAR(fp.pelvis_offset(), std::min(drop, 0.0f), 1e-3f);
    CHECK(max_step < 0.05f);  // eased in over several frames
    CHECK_NEAR(distance(c.wpos("thigh_l"), c.wpos("calf_l")),
               distance(anim_model[static_cast<std::size_t>(c.b("thigh_l"))].translation,
                        anim_model[static_cast<std::size_t>(c.b("calf_l"))].translation),
               1e-4f);
    CHECK(validate_pose(c.s, c.pose.local).is_ok());
  }
}

TEST_CASE("procedural/foot placement aligns planted feet with slopes") {
  const float slope_angle = deg_to_rad(20.0f);
  const auto slope = HeightfieldGround::slope(slope_angle);
  Character c(rigs::humanoid(rigs::BindStyle::BoneAligned),
              Transform::from_translation({0.0f, slope.height(0.0f, 2.0f), 2.0f}));
  FootPlacement fp(c.b("pelvis"), c.legs(), &slope);
  for (int i = 0; i < 90; ++i) {
    PoseContext ctx = c.frame(1.0f / 60.0f);
    fp.apply(ctx);
  }
  std::vector<Transform> anim_model(c.s.bone_count());
  local_to_model(c.s, c.anim.local, anim_model);
  const auto foot = static_cast<std::size_t>(c.b("foot_l"));
  const Quat applied = c.model[foot].rotation * conjugate(anim_model[foot].rotation);
  const Quat expected = from_to(Vec3::unit_y(), slope.normal(0.1f, 2.0f));
  CHECK(angle(conjugate(expected) * applied) < 0.02f);
  CHECK(fp.debug()[0].plant > 0.99f);
}

TEST_CASE("procedural/locomotion controller accelerates naturally and predicts exactly") {
  LocomotionController lc;
  const Vec3 desired{0, 0, 3};
  float prev_speed = 0.0f;
  bool smooth = true;
  for (int i = 0; i < 120; ++i) {
    lc.update(desired, 0.0f, 1.0f / 60.0f);
    const float sp = length(lc.velocity);
    smooth = smooth && sp >= prev_speed - 1e-5f && sp - prev_speed < 0.2f;
    prev_speed = sp;
  }
  CHECK(smooth);
  CHECK_NEAR(length(lc.velocity), 3.0f, 0.03f);
  // Prediction from a mid-acceleration state matches stepping.
  LocomotionController a;
  a.update({2, 0, -1}, 1.0f, 0.1f);
  LocomotionController b = a;
  const float times[3] = {0.2f, 0.5f, 1.0f};
  Vec3 pos[3];
  float yaws[3];
  a.predict({-3, 0, 2}, -2.5f, times, pos, yaws);
  int steps_done = 0;
  for (int k = 0; k < 3; ++k) {
    const int steps = static_cast<int>(std::lround(times[k] / 0.001f));  // integer steps: no float drift
    for (; steps_done < steps; ++steps_done) b.update({-3, 0, 2}, -2.5f, 0.001f);
    CHECK_VEC_NEAR(b.position, pos[k], 2e-3f);
    CHECK_NEAR(wrap_angle(b.yaw - yaws[k]), 0.0f, 2e-3f);
  }
  // Yaw takes the short way round across +-pi.
  LocomotionController turn;
  turn.teleport({}, 3.0f);
  turn.update({}, -3.0f, 0.05f);
  CHECK(turn.yaw > 3.0f || turn.yaw < -3.0f);
}

TEST_CASE("procedural/lean and orientation warp") {
  Character c(rigs::humanoid(rigs::BindStyle::BoneAligned));
  LeanModifier lean({c.b("spine_01"), c.b("spine_02"), c.b("spine_03")}, {0.3f, 0.35f, 0.35f});
  lean.acceleration = {0, 0, 6};
  const Vec3 head0 = [&] {
    PoseContext ctx = c.frame(0.0f);
    return ctx.bone_model_position(c.b("head"));
  }();
  for (int i = 0; i < 60; ++i) {
    PoseContext ctx = c.frame(1.0f / 60.0f);
    lean.apply(ctx);
  }
  CHECK(c.model[static_cast<std::size_t>(c.b("head"))].translation.z > head0.z + 0.05f);
  CHECK_NEAR(length(lean.current_lean()), std::min(6.0f * lean.radians_per_accel, lean.max_lean), 1e-3f);

  OrientationWarp warp(c.b("pelvis"), {c.b("spine_01"), c.b("spine_02"), c.b("spine_03")}, {0.3f, 0.3f, 0.4f});
  warp.angle = 0.5f;
  for (int i = 0; i < 90; ++i) {
    PoseContext ctx = c.frame(1.0f / 60.0f);
    warp.apply(ctx);
  }
  std::vector<Transform> anim_model(c.s.bone_count());
  local_to_model(c.s, c.anim.local, anim_model);
  const auto chest = static_cast<std::size_t>(c.b("spine_03"));
  const auto thigh = static_cast<std::size_t>(c.b("thigh_l"));
  CHECK_QUAT_NEAR(c.model[chest].rotation, anim_model[chest].rotation, 1e-4f);
  CHECK_QUAT_NEAR(c.model[thigh].rotation * conjugate(anim_model[thigh].rotation), from_axis_angle(Vec3::unit_y(), 0.5f), 1e-4f);
  CHECK_NEAR(OrientationWarp::angle_for(0.0f, {1, 0, 0}), kHalfPi, 1e-5f);
  CHECK_NEAR(OrientationWarp::angle_for(0.0f, {0, 0, -2}), 0.0f, 1e-5f);
  CHECK_NEAR(OrientationWarp::angle_for(0.0f, {0.1f, 0, 0}), 0.0f, 1e-6f);
}

TEST_CASE("procedural/support polygon geometry") {
  const auto hull = convex_hull({{0, 0}, {1, 0}, {1, 1}, {0, 1}, {0.5f, 0.5f}, {1, 0}});
  CHECK(hull.size() == 4);
  CHECK_NEAR(signed_distance_to_polygon({0.5f, 0.5f}, hull), -0.5f, 1e-6f);
  Vec2 c;
  CHECK_NEAR(signed_distance_to_polygon({2.0f, 0.5f}, hull, &c), 1.0f, 1e-6f);
  CHECK_NEAR(c.x, 1.0f, 1e-6f);
  CHECK_NEAR(signed_distance_to_polygon({0.5f, 0.5f}, {{0, 0}, {1, 0}}), 0.5f, 1e-6f);  // degenerate: segment
  const Skeleton s = rigs::chain(2, 1.0f);
  std::vector<Transform> model(s.bone_count());
  local_to_model(s, s.bind_local(), model);
  const float masses[3] = {0.0f, 1.0f, 3.0f};
  CHECK_VEC_NEAR(center_of_mass(s, model, masses), (Vec3{0, 1.25f, 0}), 1e-6f);
}

TEST_CASE("procedural/balance pulls the centre of mass back over planted feet") {
  Character c(rigs::humanoid(rigs::BindStyle::BoneAligned));
  // Lean the upper body far forward so the COM leaves the feet.
  const BoneIndex spine = c.b("spine_01");
  c.anim[spine].rotation = rigs::bind_relative_rotation(c.s, spine, from_axis_angle(Vec3::unit_x(), deg_to_rad(80.0f)));
  const std::vector<BoneIndex> support = {c.b("foot_l"), c.b("ball_l"), c.b("toe_l"), c.b("foot_r"), c.b("ball_r"), c.b("toe_r")};
  BalanceModifier bal(c.s, c.b("pelvis"), support, c.legs());
  bal.settings.max_shift = 0.3f;
  std::vector<Transform> anim_model(c.s.bone_count());
  local_to_model(c.s, c.anim.local, anim_model);
  for (int i = 0; i < 90; ++i) {
    PoseContext ctx = c.frame(1.0f / 60.0f);
    bal.apply(ctx);
  }
  CHECK(bal.debug().imbalance > 0.0f);  // started out of balance
  const Vec3 com = center_of_mass(c.s, c.model, bal.masses);
  CHECK(signed_distance_to_polygon({com.x, com.z}, bal.debug().support) < 0.005f);
  for (BoneIndex b : {c.b("foot_l"), c.b("foot_r")}) {
    CHECK_VEC_NEAR(c.model[static_cast<std::size_t>(b)].translation, anim_model[static_cast<std::size_t>(b)].translation, 1e-3f);
  }
  // Already balanced: no correction.
  Character still(rigs::humanoid());
  BalanceModifier calm(still.s, still.b("pelvis"), support, still.legs());
  for (int i = 0; i < 30; ++i) {
    PoseContext ctx = still.frame(1.0f / 60.0f);
    calm.apply(ctx);
  }
  CHECK(length(calm.debug().correction) < 1e-4f);
}

TEST_CASE("procedural/aim spreads the turn over the spine and respects its limit") {
  Character c(rigs::humanoid(rigs::BindStyle::BoneAligned), Transform{from_axis_angle(Vec3::unit_y(), 0.4f), {1, 0, 1}, Vec3::one()});
  const std::vector<BoneIndex> chain = {c.b("spine_01"), c.b("spine_02"), c.b("spine_03"), c.b("neck"), c.b("head")};
  const BoneIndex head = c.b("head");
  // Head forward axis in its local frame = model +Z mapped through the bind rotation.
  const Vec3 axis = rotate(conjugate(c.s.bind_model()[static_cast<std::size_t>(head)].rotation), Vec3::unit_z());
  AimModifier aim(chain, {1, 1, 1, 1, 1}, head, axis);
  aim.target = transform_point(c.world, Vec3{8.0f, 1.6f, 6.0f});
  for (int i = 0; i < 90; ++i) {
    PoseContext ctx = c.frame(1.0f / 60.0f);
    aim.apply(ctx);
  }
  CHECK(aim.last_error() < deg_to_rad(2.0f));
  // Each spine bone carries a share of the turn rather than the neck doing it all.
  const auto s1 = static_cast<std::size_t>(c.b("spine_01"));
  CHECK(angle(c.pose.local[s1].rotation * conjugate(c.anim.local[s1].rotation)) > 0.05f);
  aim.max_angle = deg_to_rad(20.0f);
  aim.target = transform_point(c.world, Vec3{8.0f, 1.6f, -6.0f});  // behind: beyond the limit
  for (int i = 0; i < 90; ++i) {
    PoseContext ctx = c.frame(1.0f / 60.0f);
    aim.apply(ctx);
  }
  CHECK(aim.last_error() > deg_to_rad(60.0f));
  CHECK(validate_pose(c.s, c.pose.local).is_ok());
}

TEST_CASE("procedural/full pipeline is deterministic") {
  auto run = [] {
    Character c(rigs::humanoid(rigs::BindStyle::BoneAligned));
    const anim::AnimationClip walk = rigs::locomotion_clip(c.s, rigs::walk_params());
    const auto ground = HeightfieldGround::bumps(0.08f, 1.5f, 7);
    FootPlacement fp(c.b("pelvis"), c.legs(), &ground);
    LeanModifier lean({c.b("spine_01"), c.b("spine_02")}, {0.5f, 0.5f});
    LocomotionController lc;
    ModifierPipeline pipe;
    pipe.add(&fp);
    pipe.add(&lean);
    for (int i = 0; i < 200; ++i) {
      lc.update({std::sin(static_cast<float>(i) * 0.05f) * 2.0f, 0, 1.5f}, 0.3f, 1.0f / 60.0f);
      lean.acceleration = lc.acceleration;
      c.world = lc.root();
      c.world.translation.y = ground.height(c.world.translation.x, c.world.translation.z);
      walk.sample(static_cast<float>(i) / 60.0f, true, c.s.bind_local(), c.anim.local);
      PoseContext ctx = c.frame(1.0f / 60.0f);
      pipe.run(ctx);
    }
    return c.pose.local;
  };
  const auto a = run(), b = run();
  CHECK(std::memcmp(a.data(), b.data(), a.size() * sizeof(Transform)) == 0);
}
