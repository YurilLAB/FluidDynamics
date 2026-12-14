#include "fd/anim/blend.hpp"
#include "fd/attach/attachment.hpp"
#include "fd/ik/solvers.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd_test.hpp"
#include "test_util.hpp"

using namespace fd;
using namespace fd::attach;

namespace {
const Transform kSocketOffset{from_axis_angle(Vec3::unit_x(), 0.3f), {0.08f, 0.0f, 0.02f}, Vec3::one()};
}

TEST_CASE("attach/socket set validation") {
  const Skeleton s = rigs::humanoid();
  SocketSet sockets;
  CHECK(sockets.add(s, "grip_r", "hand_r", kSocketOffset).is_ok());
  CHECK(sockets.add(s, "grip_r", "hand_r", {}).code() == Errc::already_exists);
  CHECK(sockets.add(s, "x", "no_such_bone", {}).code() == Errc::not_found);
  CHECK(sockets.add(s, "", "hand_r", {}).code() == Errc::invalid_argument);
  CHECK(sockets.find("grip_r") == 0);
  CHECK(sockets.find("nope") == -1);
}

TEST_CASE("attach/weapons with different grips share one hand socket through blending and IK") {
  const Skeleton s = rigs::humanoid(rigs::BindStyle::BoneAligned);
  SocketSet sockets;
  REQUIRE(sockets.add(s, "grip_r", "hand_r", kSocketOffset).is_ok());
  AttachmentSystem sys;
  const OwnerId me = sys.register_owner(&sockets);
  const auto pistol = sys.create("pistol");
  const auto rifle = sys.create("rifle");
  AttachParams pistol_cfg, rifle_cfg;
  pistol_cfg.grip = {from_axis_angle(Vec3::unit_y(), 0.2f), {0.0f, -0.05f, 0.02f}, Vec3::one()};
  rifle_cfg.grip = {from_axis_angle(Vec3::unit_z(), -0.4f), {0.0f, -0.08f, -0.25f}, Vec3::one()};
  REQUIRE(sys.attach_to_socket(pistol, me, "grip_r", pistol_cfg).is_ok());
  REQUIRE(sys.attach_to_socket(rifle, me, "grip_r", rifle_cfg).is_ok());
  CHECK(sys.attach_to_socket(pistol, me, "missing").code() == Errc::not_found);

  const anim::AnimationClip walk = rigs::locomotion_clip(s, rigs::walk_params());
  const anim::AnimationClip idle = rigs::idle_clip(s);
  std::vector<Transform> a(s.bone_count()), b(s.bone_count()), local(s.bone_count()), model(s.bone_count());
  fdtest::Rng rng(41);
  const BoneIndex hand = s.find("hand_r");
  for (int i = 0; i < 200; ++i) {
    walk.sample(rng.uniform(0, 2), true, s.bind_local(), a);
    idle.sample(rng.uniform(0, 3), true, s.bind_local(), b);
    anim::blend_poses(a, b, rng.uniform(0, 1), local);
    local_to_model(s, local, model);
    if (i % 2) {  // IK moves the hand after blending
      ik::solve_two_bone(s, s.find("upperarm_r"), s.find("lowerarm_r"), hand,
                         model[static_cast<std::size_t>(s.find("upperarm_r"))].translation + rng.unit_vector() * 0.4f, {},
                         local, model);
    }
    const Transform world{from_axis_angle(Vec3::unit_y(), rng.uniform(-3, 3)), rng.vec(-10, 10), Vec3::one()};
    REQUIRE(sys.set_owner_pose(me, world, model).is_ok());
    sys.update();
    const Transform socket_world = world * sockets.model_transform(0, model);
    // Each object's own grip frame lands exactly on the socket.
    CHECK(near_equal(*sys.world(pistol) * pistol_cfg.grip, socket_world, 1e-4f));
    CHECK(near_equal(*sys.world(rifle) * rifle_cfg.grip, socket_world, 1e-4f));
    // The socket rides on the hand bone.
    CHECK(near_equal(socket_world, world * model[static_cast<std::size_t>(hand)] * kSocketOffset, 1e-5f));
  }
}

TEST_CASE("attach/hierarchies resolve parents first, reject cycles, detach without popping") {
  const Skeleton s = rigs::humanoid();
  SocketSet sockets;
  REQUIRE(sockets.add(s, "back", "spine_03", Transform::from_translation({0, 0, -0.15f})).is_ok());
  AttachmentSystem sys;
  const OwnerId me = sys.register_owner(&sockets);
  // Create the child before its parent so creation order != update order.
  const auto scope = sys.create("scope");
  const auto rifle = sys.create("rifle");
  const auto sling = sys.create("sling");
  AttachParams on_rail;
  on_rail.offset = Transform::from_translation({0, 0.05f, 0.1f});
  REQUIRE(sys.attach_to_attachment(scope, rifle, on_rail).is_ok());
  REQUIRE(sys.attach_to_attachment(rifle, sling).is_ok());
  REQUIRE(sys.attach_to_socket(sling, me, "back").is_ok());
  CHECK(sys.attach_to_attachment(sling, scope).code() == Errc::cycle_detected);
  CHECK(sys.attach_to_attachment(rifle, rifle).code() == Errc::cycle_detected);

  std::vector<Transform> model(s.bone_count());
  local_to_model(s, s.bind_local(), model);
  const Transform world = Transform::from_translation({1, 0, 2});
  REQUIRE(sys.set_owner_pose(me, world, model).is_ok());
  sys.update();
  const Transform back = world * sockets.model_transform(0, model);
  CHECK(near_equal(*sys.world(sling), back, 1e-6f));
  CHECK(near_equal(*sys.world(rifle), back, 1e-6f));
  CHECK(near_equal(*sys.world(scope), back * on_rail.offset, 1e-6f));

  // Detach keeps the world transform; moving the owner no longer moves it.
  const Transform before = *sys.world(rifle);
  REQUIRE(sys.detach(rifle).is_ok());
  CHECK(!sys.is_attached(rifle));
  REQUIRE(sys.set_owner_pose(me, Transform::from_translation({5, 0, 0}), model).is_ok());
  sys.update();
  CHECK(near_equal(*sys.world(rifle), before, 1e-6f));
  CHECK(near_equal(*sys.world(scope), before * on_rail.offset, 1e-6f));  // still follows the rifle

  // Destroying a parent frees its children in place; stale handles are rejected after reuse.
  const Transform scope_before = *sys.world(scope);
  REQUIRE(sys.destroy(rifle).is_ok());
  CHECK(!sys.alive(rifle));
  CHECK(!sys.is_attached(scope));
  CHECK(near_equal(*sys.world(scope), scope_before, 1e-6f));
  const auto reused = sys.create("knife");
  CHECK(reused.index == rifle.index);
  CHECK(!(reused == rifle));
  CHECK(sys.world(rifle).status().code() == Errc::not_found);
  CHECK(sys.destroy(rifle).code() == Errc::not_found);
  CHECK(sys.count() == 3);

  // Partial inheritance: translation only.
  const auto marker = sys.create("marker");
  AttachParams pos_only;
  pos_only.inherit = kInheritTranslation;
  REQUIRE(sys.attach_to_socket(marker, me, "back", pos_only).is_ok());
  const Transform turned{from_axis_angle(Vec3::unit_y(), 1.0f), {2, 0, 0}, Vec3::one()};
  REQUIRE(sys.set_owner_pose(me, turned, model).is_ok());
  sys.update();
  CHECK_QUAT_NEAR(sys.world(marker)->rotation, Quat::identity(), 1e-6f);
  CHECK_VEC_NEAR(sys.world(marker)->translation, (turned * sockets.model_transform(0, model)).translation, 1e-6f);

  // Unregistering the owner frees everything attached to it.
  REQUIRE(sys.unregister_owner(me).is_ok());
  CHECK(!sys.is_attached(marker));
  CHECK(!sys.is_attached(sling));
  CHECK(sys.set_owner_pose(me, world, model).code() == Errc::not_found);
}
