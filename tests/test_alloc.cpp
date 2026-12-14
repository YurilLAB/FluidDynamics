// Memory validation: once warmed up, a full character frame (state machine + layers, every
// procedural modifier, physics, grips, attachments, motion matching) must not touch the heap.
// Global operator new is replaced in this test binary to count allocations.
#include <atomic>
#include <cstdlib>
#include <new>

#include "fd/anim/layer_stack.hpp"
#include "fd/anim/state_machine.hpp"
#include "fd/attach/attachment.hpp"
#include "fd/ik/ik_rig.hpp"
#include "fd/interaction/grip.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd/motion/motion_matching.hpp"
#include "fd/physics/physical_animation.hpp"
#include "fd/procedural/aim.hpp"
#include "fd/procedural/balance.hpp"
#include "fd/procedural/foot_placement.hpp"
#include "fd/procedural/locomotion.hpp"
#include "fd_test.hpp"

// AddressSanitizer replaces operator new itself; counting is impossible there, so this test
// skips under ASan (the plain and MSVC builds run it).
#if defined(__SANITIZE_ADDRESS__)
#define FD_UNDER_ASAN 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define FD_UNDER_ASAN 1
#endif
#endif

namespace {
std::atomic<long long> g_allocations{0};
}

#ifndef FD_UNDER_ASAN

// The replacements below pair malloc/free on purpose; GCC cannot see that operator new is ours.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
#endif

void* operator new(std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n == 0 ? 1 : n)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }
#endif

using namespace fd;

TEST_CASE("alloc/a warmed-up full character frame performs no heap allocations") {
#ifdef FD_UNDER_ASAN
  std::printf("    skipped: AddressSanitizer owns operator new\n");
  return;
#endif
  const Skeleton s = rigs::humanoid(rigs::BindStyle::BoneAligned);
  auto b = [&](const char* n) { return s.find(n); };
  const anim::AnimationClip idle = rigs::idle_clip(s);
  const anim::AnimationClip walk = rigs::locomotion_clip(s, rigs::walk_params());
  const anim::AnimationClip run = rigs::locomotion_clip(s, rigs::run_params());
  const anim::AnimationClip lean_clip = rigs::lean_pose_clip(s, 0.3f, 0.0f);

  // Animation: locomotion state machine (idle -> blend space) + additive lean layer.
  anim::StateMachine sm;
  sm.add_state("idle", std::make_unique<anim::ClipPlayer>(&idle));
  auto bs = std::make_unique<anim::BlendSpace1D>();
  bs->add(&walk, 1.4f);
  bs->add(&run, 3.5f);
  anim::BlendSpace1D* blend_space = bs.get();
  sm.add_state("move", std::move(bs));
  sm.add_transition({0, 1, 0.25f, [](const anim::Parameters& p) { return p.get("speed") > 0.2f; }, 0, true, true});
  sm.add_transition({1, 0, 0.3f, [](const anim::Parameters& p) { return p.get("speed") <= 0.2f; }, 0, false, true});
  anim::ClipPlayer lean_player(&lean_clip);
  anim::LayerStack layers(s);
  layers.add_layer({"base", &sm, anim::LayerMode::Override, {}, 1.0f, {}});
  layers.add_layer({"lean", &lean_player, anim::LayerMode::Additive, BoneMask::subtree(s, b("spine_01")), 0.5f, {}});

  // Procedural + physics pipeline.
  const auto ground = proc::HeightfieldGround::bumps(0.05f, 2.0f, 3);
  std::vector<proc::LegSetup> legs = {{b("thigh_l"), b("calf_l"), b("foot_l"), 0.08f, Vec3::unit_z()},
                                      {b("thigh_r"), b("calf_r"), b("foot_r"), 0.08f, Vec3::unit_z()}};
  proc::FootPlacement feet(b("pelvis"), legs, &ground);
  proc::BalanceModifier balance(s, b("pelvis"), {b("foot_l"), b("ball_l"), b("foot_r"), b("ball_r")}, legs);
  proc::LeanModifier lean({b("spine_01"), b("spine_02")}, {0.5f, 0.5f});
  proc::OrientationWarp warp(b("pelvis"), {b("spine_01"), b("spine_02"), b("spine_03")}, {0.3f, 0.3f, 0.4f});
  proc::AimModifier aim({b("spine_01"), b("spine_02"), b("spine_03"), b("neck"), b("head")}, {1, 1, 1, 1, 1}, b("head"),
                        rotate(conjugate(s.bind_model()[static_cast<std::size_t>(b("head"))].rotation), Vec3::unit_z()));
  ik::IKRig ikrig;
  ik::Goal reach;
  reach.name = "reach";
  reach.solver = ik::SolverType::Fabrik;
  reach.chain = *ik::Chain::from_names(s, "spine_03", "hand_l");
  reach.weight = 0.5f;
  (void)ikrig.add_goal(s, reach);
  BoneMask simulated = BoneMask::subtree(s, b("pelvis"));
  phys::PhysicalAnimation physics(s, simulated);
  physics.ground = &ground;
  physics.set_base_weights(BoneMask::subtree(s, b("clavicle_r"), 0.3f));
  interact::GripController grip({b("upperarm_l"), b("lowerarm_l"), b("hand_l"), {}, {}},
                                {b("upperarm_r"), b("lowerarm_r"), b("hand_r"), {}, {}});
  interact::GripTarget fore;
  fore.space = interact::GripTarget::Space::Bone;
  fore.bone = b("hand_r");
  fore.grip = Transform::from_translation({0.0f, 0.0f, 0.3f});
  grip.grab(interact::Hand::Left, fore, 0.2f);
  ModifierPipeline pipe;
  for (PoseModifier* m : std::initializer_list<PoseModifier*>{&warp, &lean, &balance, &feet, &ikrig, &aim, &grip, &physics}) {
    pipe.add(m);
  }

  // Attachments and the root controller.
  attach::SocketSet sockets;
  (void)sockets.add(s, "grip_r", "hand_r", {});
  attach::AttachmentSystem attachments;
  const attach::OwnerId me = attachments.register_owner(&sockets);
  const auto rifle = attachments.create("rifle");
  (void)attachments.attach_to_socket(rifle, me, "grip_r");
  proc::LocomotionController controller;

  // A motion-matching source evaluated alongside (not driving) the character.
  mm::MotionDatabase db;
  mm::FeatureSettings fs;
  fs.left_foot = b("foot_l");
  fs.right_foot = b("foot_r");
  fs.hips = b("pelvis");
  (void)db.build(s, {{&idle, {}, 0.0f}, {&walk, {0, 0, 1.4f}, 0.0f}, {&run, {0, 0, 3.5f}, 0.0f}}, fs);
  mm::MotionMatcher matcher(db);
  std::vector<Transform> mm_pose(s.bone_count());

  std::vector<Transform> local(s.bone_count()), model(s.bone_count());
  auto frame = [&](int i) {
    const float dt = 1.0f / 60.0f;
    const float speed = (i / 40) % 2 ? 3.0f : 0.0f;
    controller.update({0, 0, speed}, 0.4f * std::sin(static_cast<float>(i) * 0.02f), dt);
    sm.params().set("speed", length(controller.velocity));
    blend_space->set_parameter(length(controller.velocity));
    layers.advance(dt);
    layers.evaluate(local);
    local_to_model(s, local, model);
    Transform world = controller.root();
    world.translation.y = ground.height(world.translation.x, world.translation.z);
    lean.acceleration = controller.acceleration;
    warp.angle = proc::OrientationWarp::angle_for(controller.yaw, controller.velocity);
    aim.target = world.translation + Vec3{3, 1.5f, 5};
    ikrig.goal(0).target = world.translation + Vec3{0.3f, 1.2f, 0.4f};
    if (i % 50 == 25) physics.hit(b("spine_03"), {0, 0, -10});
    PoseContext ctx{&s, local, model, world, dt};
    pipe.run(ctx);
    (void)attachments.set_owner_pose(me, world, model);
    attachments.update();
    const Vec3 traj[3] = {{0, 0, speed * 0.2f}, {0, 0, speed * 0.4f}, {0, 0, speed * 0.8f}};
    const Vec3 dirs[3] = {Vec3::unit_z(), Vec3::unit_z(), Vec3::unit_z()};
    matcher.set_trajectory(traj, dirs);
    matcher.advance(dt);
    matcher.evaluate(s, mm_pose);
  };
  for (int i = 0; i < 120; ++i) frame(i);  // warm-up: grows every buffer to its working size
  const long long before = g_allocations.load();
  for (int i = 120; i < 600; ++i) frame(i);
  const long long during = g_allocations.load() - before;
  std::printf("    heap allocations over 480 steady-state frames: %lld\n", during);
  CHECK(during == 0);
  CHECK(pipe.fault_count() == 0);
  CHECK(validate_pose(s, local).is_ok());
}
