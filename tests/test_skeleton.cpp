#include <algorithm>
#include <limits>

#include "fd/io/test_rigs.hpp"
#include "fd/skeleton/bone_mask.hpp"
#include "fd/skeleton/modifier.hpp"
#include "fd_test.hpp"
#include "test_util.hpp"

using namespace fd;

TEST_CASE("skeleton/builder rejects bad hierarchies") {
  CHECK(SkeletonBuilder{}.build().status().code() == Errc::invalid_argument);
  {
    SkeletonBuilder b;
    b.add_bone("a", "", {}).add_bone("a", "", {});
    CHECK(b.build().status().code() == Errc::already_exists);
  }
  {
    SkeletonBuilder b;
    b.add_bone("a", "", {}).add_bone("b", "missing", {});
    CHECK(b.build().status().code() == Errc::not_found);
  }
  {
    SkeletonBuilder b;
    b.add_bone("a", "b", {}).add_bone("b", "a", {});
    CHECK(b.build().status().code() == Errc::cycle_detected);
  }
  {
    SkeletonBuilder b;
    b.add_bone("r", "", {}).add_bone("a", "c", {}).add_bone("c", "a", {});  // cycle beside a valid root
    CHECK(b.build().status().code() == Errc::cycle_detected);
  }
  {
    SkeletonBuilder b;
    Transform t;
    t.translation.x = std::numeric_limits<float>::quiet_NaN();
    b.add_bone("a", "", t);
    CHECK(b.build().status().code() == Errc::non_finite);
  }
  {
    SkeletonBuilder b;
    Transform t;
    t.scale = {1, 0, 1};
    b.add_bone("a", "", t);
    CHECK(b.build().status().code() == Errc::invalid_argument);
  }
  {
    SkeletonBuilder b;
    b.add_bone("", "", {});
    CHECK(!b.build().has_value());
  }
}

TEST_CASE("skeleton/builder sorts parents first and answers queries") {
  SkeletonBuilder b;
  b.add_bone("hand", "arm", Transform::from_translation({0, 0, 1}));
  b.add_bone("root", "", Transform::identity());
  b.add_bone("arm", "root", Transform::from_translation({0, 1, 0}));
  b.add_bone("leg", "root", Transform::from_translation({0, -1, 0}));
  auto r = b.build();
  REQUIRE(r.has_value());
  const Skeleton& s = *r;
  REQUIRE(s.bone_count() == 4);
  for (std::size_t i = 0; i < s.bone_count(); ++i) CHECK(s.parents()[i] < static_cast<BoneIndex>(i));
  const BoneIndex root = s.find("root"), arm = s.find("arm"), hand = s.find("hand"), leg = s.find("leg");
  CHECK(root == 0);
  CHECK(s.find("nope") == kInvalidBone);
  CHECK(s.parent(hand) == arm);
  CHECK(s.is_ancestor_or_self(root, hand));
  CHECK(!s.is_ancestor_or_self(leg, hand));
  CHECK(s.chain(root, hand) == (std::vector<BoneIndex>{root, arm, hand}));
  CHECK(s.chain(leg, hand).empty());
  CHECK(s.depth(hand) == 2);
  CHECK(s.children(root).size() == 2);
  CHECK_VEC_NEAR(s.bind_model()[static_cast<std::size_t>(hand)].translation, (Vec3{0, 1, 1}), 1e-6f);
}

TEST_CASE("skeleton/built-in rigs: both bind styles share joint positions") {
  const Skeleton a = rigs::humanoid(rigs::BindStyle::Identity);
  const Skeleton b = rigs::humanoid(rigs::BindStyle::BoneAligned);
  REQUIRE(a.bone_count() == 50);
  REQUIRE(b.bone_count() == a.bone_count());
  bool any_rotated = false;
  for (std::size_t i = 0; i < a.bone_count(); ++i) {
    CHECK(a.name(static_cast<BoneIndex>(i)) == b.name(static_cast<BoneIndex>(i)));
    CHECK_VEC_NEAR(a.bind_model()[i].translation, b.bind_model()[i].translation, 1e-5f);
    any_rotated = any_rotated || !near_equal(b.bind_local()[i].rotation, Quat::identity(), 1e-3f);
  }
  CHECK(any_rotated);
  // Bone-aligned style: local +Y of the thigh points at the knee.
  const BoneIndex thigh = b.find("thigh_l"), calf = b.find("calf_l");
  const Vec3 dir = normalize(b.bind_model()[static_cast<std::size_t>(calf)].translation -
                             b.bind_model()[static_cast<std::size_t>(thigh)].translation);
  CHECK_VEC_NEAR(rotate(b.bind_model()[static_cast<std::size_t>(thigh)].rotation, Vec3::unit_y()), dir, 1e-5f);
  CHECK(rigs::quadruped().bone_count() == 28);
  CHECK(rigs::chain(5, 0.5f).bone_count() == 6);
}

TEST_CASE("skeleton/local and model conversions round trip") {
  const Skeleton s = rigs::humanoid(rigs::BindStyle::BoneAligned);
  fdtest::Rng rng(11);
  Pose pose = Pose::bind(s);
  for (auto& t : pose.local) {
    t.rotation = rng.rotation();
    t.scale = Vec3(rng.uniform(0.8f, 1.2f));
  }
  std::vector<Transform> model(s.bone_count()), local(s.bone_count());
  local_to_model(s, pose.local, model);
  model_to_local(s, model, local);
  for (std::size_t i = 0; i < local.size(); ++i) CHECK(near_equal(local[i], pose.local[i], 2e-4f));
  // update_model_from equals a full pass after a local edit.
  const BoneIndex b = s.find("upperarm_l");
  pose[b].rotation = rng.rotation();
  std::vector<Transform> full(s.bone_count());
  local_to_model(s, pose.local, full);
  update_model_from(s, b, pose.local, model);
  for (std::size_t i = 0; i < model.size(); ++i) CHECK(near_equal(model[i], full[i], 1e-6f));
  // set_model_rotation hits the requested model rotation.
  const Quat target = rng.rotation();
  set_model_rotation(s, b, target, pose.local, model);
  update_model_from(s, b, pose.local, model);
  CHECK_QUAT_NEAR(model[static_cast<std::size_t>(b)].rotation, target, 1e-5f);
}

TEST_CASE("skeleton/pose validation and sanitising") {
  const Skeleton s = rigs::chain(3, 1.0f);
  Pose p = Pose::bind(s);
  CHECK(validate_pose(s, p.local).is_ok());
  p.local[2].translation.y = std::numeric_limits<float>::infinity();
  CHECK(validate_pose(s, p.local).code() == Errc::non_finite);
  CHECK(sanitize_pose(p.local, s.bind_local()) == 1);
  CHECK(validate_pose(s, p.local).is_ok());
  p.local[1].rotation = {0, 0, 0, 2};
  CHECK(validate_pose(s, p.local).code() == Errc::invalid_argument);
  Pose small(2);
  CHECK(validate_pose(s, small.local).code() == Errc::size_mismatch);
}

TEST_CASE("skeleton/bone masks") {
  const Skeleton s = rigs::humanoid();
  const BoneIndex spine = s.find("spine_01");
  const BoneMask upper = BoneMask::subtree(s, spine);
  CHECK(upper.weight(s.find("hand_l")) == 1.0f);
  CHECK(upper.weight(s.find("thigh_l")) == 0.0f);
  CHECK(upper.weight(s.find("pelvis")) == 0.0f);
  CHECK(upper.inverted().weight(s.find("thigh_l")) == 1.0f);
  const BoneMask ramp = BoneMask::subtree_ramp(s, spine, 0.25f, 2);
  CHECK_NEAR(ramp.weight(spine), 0.25f, 1e-6f);
  CHECK_NEAR(ramp.weight(s.find("spine_02")), 0.625f, 1e-6f);
  CHECK_NEAR(ramp.weight(s.find("spine_03")), 1.0f, 1e-6f);
  CHECK(BoneMask{}.weight(3) == 1.0f);
  CHECK(BoneMask::combine_max(upper, upper.inverted()).weight(s.find("thigh_l")) == 1.0f);
  CHECK(BoneMask::combine_mul(upper, ramp).weight(s.find("spine_02")) == ramp.weight(s.find("spine_02")));
}

namespace {
struct RotateModifier final : PoseModifier {
  BoneIndex bone = 1;
  Quat rot = from_axis_angle(Vec3::unit_z(), 1.0f);
  int* order_log = nullptr;
  int id = 0;
  bool poison = false;
  std::string_view name() const override { return "rotate"; }
  void apply(PoseContext& ctx) override {
    if (order_log != nullptr) *order_log = *order_log * 10 + id;
    ctx.local[static_cast<std::size_t>(bone)].rotation = rot * ctx.local[static_cast<std::size_t>(bone)].rotation;
    if (poison) ctx.local[0].translation.x = std::numeric_limits<float>::quiet_NaN();
    ctx.refresh_model();
  }
};
}  // namespace

TEST_CASE("skeleton/modifier pipeline: order, weight, clamp and NaN revert") {
  const Skeleton s = rigs::chain(3, 1.0f);
  Pose pose = Pose::bind(s);
  std::vector<Transform> model(s.bone_count());
  local_to_model(s, pose.local, model);
  PoseContext ctx{&s, pose.local, model, Transform::identity(), 1.0f / 60.0f};
  auto reset = [&] {
    pose = Pose::bind(s);
    ctx.local = pose.local;
    local_to_model(s, pose.local, model);
  };

  int log = 0;
  RotateModifier a, b;
  a.id = 1;
  b.id = 2;
  a.order_log = b.order_log = &log;
  a.priority = 5;
  b.priority = -1;
  ModifierPipeline pipe;
  pipe.add(&a);
  pipe.add(&b);
  pipe.run(ctx);
  CHECK(log == 21);  // b (priority -1) before a
  CHECK(pipe.modifiers()[0] == &b);
  CHECK(pipe.last_reports()[1].modifier == &a);

  // Weight 0.5 gives half the rotation.
  reset();
  b.enabled = false;
  a.weight = 0.5f;
  pipe.run(ctx);
  CHECK_NEAR(angle(pose.local[1].rotation), 0.5f, 1e-3f);
  std::vector<Transform> expect(s.bone_count());
  local_to_model(s, pose.local, expect);
  for (std::size_t i = 0; i < model.size(); ++i) CHECK(near_equal(model[i], expect[i], 1e-6f));

  // Rotation cap.
  reset();
  a.weight = 1.0f;
  a.max_rotation_delta = 0.25f;
  pipe.run(ctx);
  CHECK_NEAR(angle(pose.local[1].rotation), 0.25f, 1e-4f);
  CHECK(pipe.last_reports()[1].clamped_bones == 1);

  // Non-finite output is reverted and counted.
  reset();
  a.max_rotation_delta = kPi;
  a.poison = true;
  pipe.run(ctx);
  CHECK(pipe.fault_count() == 1);
  CHECK(pipe.last_reports()[1].reverted);
  CHECK(validate_pose(s, pose.local).is_ok());
  CHECK(near_equal(pose.local[1], s.bind_local()[1], 1e-6f));
  CHECK(pipe.remove(&a));
  CHECK(!pipe.remove(&a));
}
