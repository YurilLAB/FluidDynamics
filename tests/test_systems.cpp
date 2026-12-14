// Interaction, retargeting and motion matching.
#include <algorithm>

#include "fd/interaction/grip.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd/motion/motion_matching.hpp"
#include "fd/retarget/retarget.hpp"
#include "fd_test.hpp"
#include "test_util.hpp"

using namespace fd;

namespace {

bool is_finger(const std::string& n) {
  return n.find("thumb") != std::string::npos || n.find("index") != std::string::npos || n.find("middle") != std::string::npos;
}

// Copy of a skeleton with bind translations scaled, optionally without fingers.
Skeleton rescaled(const Skeleton& s, float scale, bool drop_fingers) {
  SkeletonBuilder b;
  for (std::size_t i = 0; i < s.bone_count(); ++i) {
    const auto bi = static_cast<BoneIndex>(i);
    if (drop_fingers && is_finger(s.name(bi))) continue;
    Transform t = s.bind_local()[i];
    t.translation *= scale;
    const BoneIndex p = s.parent(bi);
    b.add_bone(s.name(bi), p == kInvalidBone ? "" : s.name(p), t);
  }
  return std::move(b.build()).value();
}

std::vector<BoneIndex> bones(const Skeleton& s, std::initializer_list<const char*> names) {
  std::vector<BoneIndex> out;
  for (const char* n : names) out.push_back(s.find(n));
  return out;
}

}  // namespace

TEST_CASE("interaction/grip frames on cylinder handles") {
  interact::CylinderHandle h;
  h.radius = 0.02f;
  h.half_length = 0.1f;
  const Transform obj = Transform::from_translation({1, 1, 1});
  Transform g = interact::grip_on_cylinder(h, obj, {1.3f, 1.05f, 1.0f});
  CHECK_VEC_NEAR(g.translation, (Vec3{1.02f, 1.05f, 1.0f}), 1e-6f);
  CHECK_VEC_NEAR(rotate(g.rotation, Vec3::unit_z()), Vec3::unit_x(), 1e-6f);
  CHECK_VEC_NEAR(rotate(g.rotation, Vec3::unit_y()), Vec3::unit_y(), 1e-6f);
  g = interact::grip_on_cylinder(h, obj, {1.3f, 3.0f, 1.0f});
  CHECK_NEAR(g.translation.y, 1.1f, 1e-6f);  // clamped to the handle
}

TEST_CASE("interaction/fingers curl until they touch the handle") {
  const Skeleton s = rigs::humanoid(rigs::BindStyle::BoneAligned);
  std::vector<interact::FingerChain> fingers = {
      interact::FingerChain::make(s, bones(s, {"index_01_l", "index_02_l", "index_03_l", "index_04_l"}), -Vec3::unit_z()),
      interact::FingerChain::make(s, bones(s, {"middle_01_l", "middle_02_l", "middle_03_l", "middle_04_l"}), -Vec3::unit_z()),
  };
  float base_curl[2] = {};
  const float radii[2] = {0.035f, 0.015f};
  for (int r = 0; r < 2; ++r) {
    Pose p = Pose::bind(s);
    std::vector<Transform> model(s.bone_count());
    local_to_model(s, p.local, model);
    // Handle held against the palm, under the first finger segments (palm faces -Y in T-pose).
    const Vec3 axis_point{0.80f, 1.45f - (radii[r] + 0.012f), 0.0f};
    const float err = interact::curl_fingers_to_cylinder(s, fingers, axis_point, Vec3::unit_z(), radii[r], 1.0f, p.local, model);
    CHECK(err < 2e-3f);
    std::printf("    handle radius %.3f m: mean finger contact error %.2f mm\n", static_cast<double>(radii[r]),
                static_cast<double>(err * 1000.0f));
    const auto b = static_cast<std::size_t>(s.find("index_01_l"));
    base_curl[r] = angle(conjugate(s.bind_local()[b].rotation) * p.local[b].rotation);
    CHECK(validate_pose(s, p.local).is_ok());
  }
  CHECK(base_curl[1] > base_curl[0]);  // a thinner handle needs a tighter fist
}

TEST_CASE("interaction/grip controller reaches, holds and releases") {
  const Skeleton s = rigs::humanoid(rigs::BindStyle::BoneAligned);
  interact::ArmSetup left{s.find("upperarm_l"), s.find("lowerarm_l"), s.find("hand_l"), {}, {}};
  interact::ArmSetup right{s.find("upperarm_r"), s.find("lowerarm_r"), s.find("hand_r"), {}, {}};
  interact::GripController grip(left, right);
  const Transform world{from_axis_angle(Vec3::unit_y(), 0.5f), {2, 0, 3}, Vec3::one()};
  Pose pose = Pose::bind(s);
  std::vector<Transform> model(s.bone_count()), anim_model(s.bone_count());
  local_to_model(s, s.bind_local(), anim_model);
  const auto hand = static_cast<std::size_t>(s.find("hand_r"));
  interact::GripTarget target;
  target.object = world * Transform{from_axis_angle(Vec3::unit_x(), 0.6f), anim_model[hand].translation + Vec3{0.15f, -0.2f, 0.2f}, Vec3::one()};
  grip.grab(interact::Hand::Right, target, 0.25f);
  auto frame = [&] {
    pose = Pose::bind(s);
    local_to_model(s, pose.local, model);
    PoseContext ctx{&s, pose.local, model, world, 1.0f / 60.0f};
    grip.apply(ctx);
  };
  for (int i = 0; i < 20; ++i) frame();
  CHECK(grip.grip_weight(interact::Hand::Right) == 1.0f);
  const Transform hand_world = world * model[hand];
  CHECK_VEC_NEAR(hand_world.translation, target.object.translation, 1e-4f);
  CHECK_QUAT_NEAR(hand_world.rotation, target.object.rotation, 1e-4f);
  grip.release(interact::Hand::Right, 0.2f);
  for (int i = 0; i < 15; ++i) frame();
  CHECK(grip.grip_weight(interact::Hand::Right) == 0.0f);
  CHECK(near_equal(model[hand], anim_model[hand], 1e-5f));
}

TEST_CASE("interaction/two-handed grip follows the other hand with zero lag") {
  const Skeleton s = rigs::humanoid(rigs::BindStyle::BoneAligned);
  interact::ArmSetup left{s.find("upperarm_l"), s.find("lowerarm_l"), s.find("hand_l"), {}, {}};
  interact::ArmSetup right{s.find("upperarm_r"), s.find("lowerarm_r"), s.find("hand_r"), {}, {}};
  interact::GripController grip(left, right);
  // A rifle held by the right hand; the left hand takes its fore-grip.
  interact::GripTarget fore;
  fore.space = interact::GripTarget::Space::Bone;
  fore.bone = s.find("hand_r");
  fore.object = Transform{from_axis_angle(Vec3::unit_y(), 1.4f), {0.0f, 0.05f, 0.0f}, Vec3::one()};
  fore.grip = Transform::from_translation({0.0f, 0.0f, 0.35f});
  grip.grab(interact::Hand::Left, fore, 0.0f);
  fdtest::Rng rng(51);
  for (int i = 0; i < 40; ++i) {
    Pose pose = Pose::bind(s);
    const auto ua = static_cast<std::size_t>(s.find("upperarm_r"));
    pose.local[ua].rotation = normalize(pose.local[ua].rotation * from_axis_angle(rng.unit_vector(), rng.uniform(-0.3f, 0.3f)));
    std::vector<Transform> model(s.bone_count());
    local_to_model(s, pose.local, model);
    PoseContext ctx{&s, pose.local, model, Transform::identity(), 1.0f / 60.0f};
    grip.apply(ctx);
    const Transform goal = model[static_cast<std::size_t>(s.find("hand_r"))] * fore.object * fore.grip;
    const Transform& lh = model[static_cast<std::size_t>(s.find("hand_l"))];
    if (distance(goal.translation, model[static_cast<std::size_t>(s.find("upperarm_l"))].translation) < 0.5f) {
      CHECK_VEC_NEAR(lh.translation, goal.translation, 1e-4f);  // this frame's right hand, not last frame's
    }
  }
}

TEST_CASE("retarget/proportions, bind styles and missing bones") {
  const Skeleton src = rigs::humanoid(rigs::BindStyle::Identity);
  const Skeleton dst = rescaled(rigs::humanoid(rigs::BindStyle::BoneAligned), 1.15f, true);
  const auto map = retarget::BoneMap::by_name(src, dst);
  CHECK(map.mapped_count() == dst.bone_count());
  retarget::Retargeter rt;
  CHECK(rt.init(src, dst, retarget::BoneMap{}, src.find("pelvis"), dst.find("pelvis")).code() == Errc::size_mismatch);
  REQUIRE(rt.init(src, dst, map, src.find("pelvis"), dst.find("pelvis")).is_ok());
  CHECK_NEAR(rt.scale(), 1.15f, 1e-5f);

  const anim::AnimationClip walk = rigs::locomotion_clip(src, rigs::walk_params());
  std::vector<Transform> sl(src.bone_count()), dl(dst.bone_count()), sm(src.bone_count()), dm(dst.bone_count());
  const char* pairs[][2] = {{"thigh_l", "calf_l"}, {"calf_r", "foot_r"}, {"upperarm_l", "lowerarm_l"},
                            {"spine_02", "spine_03"}, {"neck", "head"}};
  for (float t : {0.0f, 0.3f, 0.71f}) {
    walk.sample(t, true, src.bind_local(), sl);
    rt.retarget(sl, dl);
    local_to_model(src, sl, sm);
    local_to_model(dst, dl, dm);
    for (const auto& pr : pairs) {
      const Vec3 ds = normalize(sm[static_cast<std::size_t>(src.find(pr[1]))].translation - sm[static_cast<std::size_t>(src.find(pr[0]))].translation);
      const Vec3 dd = normalize(dm[static_cast<std::size_t>(dst.find(pr[1]))].translation - dm[static_cast<std::size_t>(dst.find(pr[0]))].translation);
      CHECK_VEC_NEAR(ds, dd, 1e-4f);
    }
    const auto sp = static_cast<std::size_t>(src.find("pelvis")), dp = static_cast<std::size_t>(dst.find("pelvis"));
    CHECK_VEC_NEAR(dm[dp].translation - dst.bind_model()[dp].translation,
                   (sm[sp].translation - src.bind_model()[sp].translation) * 1.15f, 1e-5f);
    CHECK(validate_pose(dst, dl).is_ok());
  }
  const anim::AnimationClip moved = rt.retarget_clip(walk, 30.0f);
  CHECK(moved.validate(dst).is_ok());
  moved.sample(0.3f, true, dst.bind_local(), dl);
  std::vector<Transform> direct(dst.bone_count());
  walk.sample(0.3f, true, src.bind_local(), sl);
  rt.retarget(sl, direct);
  for (std::size_t i = 0; i < dl.size(); ++i) CHECK(near_equal(dl[i], direct[i], 2e-3f));  // resampled at 30 Hz
}

namespace {
struct MMFixture {
  Skeleton s = rigs::humanoid();
  anim::AnimationClip idle = rigs::idle_clip(s);
  anim::AnimationClip walk = rigs::locomotion_clip(s, rigs::walk_params());
  anim::AnimationClip run = rigs::locomotion_clip(s, rigs::run_params());
  mm::MotionDatabase db;
  MMFixture() {
    mm::FeatureSettings fs;
    fs.left_foot = s.find("foot_l");
    fs.right_foot = s.find("foot_r");
    fs.hips = s.find("pelvis");
    const Status st = db.build(s,
                               {{&idle, {0, 0, 0}, 0.0f}, {&walk, {0, 0, 1.4f}, 0.0f}, {&run, {0, 0, 3.5f}, 0.0f},
                                {&walk, {0, 0, 1.4f}, 1.2f}},
                               fs);
    (void)st;
  }
  std::array<float, mm::kFeatureStride> query(float speed, float turn, std::size_t pose_frame) const {
    std::array<float, mm::kFeatureStride> raw{}, q{};
    const auto pose = db.raw_features(pose_frame);
    std::copy(pose.begin(), pose.end(), raw.begin());
    for (int k = 0; k < 3; ++k) {
      const float tau = db.settings().trajectory_times[static_cast<std::size_t>(k)];
      Vec3 p;
      for (int i = 0; i < 64; ++i) {
        const float sm = (static_cast<float>(i) + 0.5f) * tau / 64.0f;
        p += rotate(from_axis_angle(Vec3::unit_y(), turn * sm), Vec3{0, 0, speed}) * (tau / 64.0f);
      }
      const Vec3 d = rotate(from_axis_angle(Vec3::unit_y(), turn * tau), Vec3::unit_z());
      raw[static_cast<std::size_t>(2 * k)] = p.x;
      raw[static_cast<std::size_t>(2 * k + 1)] = p.z;
      raw[static_cast<std::size_t>(6 + 2 * k)] = d.x;
      raw[static_cast<std::size_t>(6 + 2 * k + 1)] = d.z;
    }
    db.normalize_query(raw, q);
    return q;
  }
};
}  // namespace

TEST_CASE("motion/database search: exact self-match and SIMD agrees with scalar") {
  const MMFixture fx;
  const std::size_t expected = static_cast<std::size_t>(std::floor(3.0f * 30.0f) + std::floor(1.1f * 30.0f) * 2 + std::floor(0.7f * 30.0f));
  CHECK(fx.db.frame_count() == expected);
  fdtest::Rng rng(61);
  for (int i = 0; i < 100; ++i) {
    const auto f = static_cast<std::size_t>(rng.next() % fx.db.frame_count());
    const auto feat = fx.db.features(f);
    const auto m = fx.db.search(feat);
    CHECK(m.cost <= 1e-10f);
    std::array<float, mm::kFeatureStride> noisy{};
    for (std::size_t k = 0; k < static_cast<std::size_t>(mm::kFeatureCount); ++k) noisy[k] = feat[k] + rng.uniform(-0.5f, 0.5f);
    const auto a = fx.db.search(noisy), b = fx.db.search_scalar(noisy);
    CHECK(a.frame == b.frame);
    CHECK_NEAR(a.cost, b.cost, 1e-3f * std::max(1.0f, b.cost));
  }
}

TEST_CASE("motion/trajectory queries pick the matching locomotion") {
  const MMFixture fx;
  const std::size_t idle_frame = fx.db.nearest_frame(0, 0.0f);
  CHECK(fx.db.frame(fx.db.search(fx.query(0.0f, 0.0f, idle_frame)).frame).clip == 0);
  CHECK(fx.db.frame(fx.db.search(fx.query(1.4f, 0.0f, fx.db.nearest_frame(1, 0.2f))).frame).clip == 1);
  CHECK(fx.db.frame(fx.db.search(fx.query(3.5f, 0.0f, fx.db.nearest_frame(2, 0.2f))).frame).clip == 2);
  CHECK(fx.db.frame(fx.db.search(fx.query(1.4f, 1.2f, fx.db.nearest_frame(1, 0.2f))).frame).clip == 3);
}

TEST_CASE("motion/matcher switches to run when asked and cross-fades") {
  const MMFixture fx;
  mm::MotionMatcher matcher(fx.db);
  matcher.force_frame(fx.db.nearest_frame(0, 0.0f));
  std::vector<Transform> out(fx.s.bone_count()), prev(fx.s.bone_count());
  matcher.evaluate(fx.s, out);
  const Vec3 pos[3] = {{0, 0, 0.7f}, {0, 0, 1.4f}, {0, 0, 2.8f}};
  const Vec3 dir[3] = {Vec3::unit_z(), Vec3::unit_z(), Vec3::unit_z()};
  matcher.set_trajectory(pos, dir);
  float worst = 0.0f;
  for (int i = 0; i < 60; ++i) {
    prev = out;
    matcher.advance(1.0f / 60.0f);
    matcher.evaluate(fx.s, out);
    for (std::size_t b = 0; b < out.size(); ++b) worst = std::max(worst, angle(conjugate(prev[b].rotation) * out[b].rotation));
  }
  CHECK(matcher.current_clip() == 2);
  CHECK(matcher.switches() >= 1);
  CHECK(worst < 0.35f);
  CHECK(validate_pose(fx.s, out).is_ok());
  std::printf("    motion db: %zu frames, %.1f KiB\n", fx.db.frame_count(), static_cast<double>(fx.db.memory_bytes()) / 1024.0);
}
