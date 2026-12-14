#include <algorithm>

#include "fd/anim/layer_stack.hpp"
#include "fd/anim/state_machine.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd_test.hpp"
#include "test_util.hpp"

using namespace fd;
using namespace fd::anim;

namespace {

std::vector<Transform> random_pose(fdtest::Rng& rng, std::size_t n) {
  std::vector<Transform> p(n);
  for (auto& t : p) t = {rng.rotation(), rng.vec(-1, 1), rng.vec(0.5f, 1.5f)};
  return p;
}

float max_pose_difference(std::span<const Transform> a, std::span<const Transform> b) {
  float m = 0.0f;
  for (std::size_t i = 0; i < a.size(); ++i) {
    m = std::max(m, angle(conjugate(a[i].rotation) * b[i].rotation));
    m = std::max(m, distance(a[i].translation, b[i].translation));
  }
  return m;
}

}  // namespace

TEST_CASE("anim/clip sampling, wrapping and interpolation modes") {
  const Skeleton s = rigs::chain(1, 1.0f);
  AnimationClip clip("test", 2.0f, s.bone_count());
  clip.track(1).translation.add(0.0f, {0, 0, 0});
  clip.track(1).translation.add(2.0f, {2, 0, 0});
  clip.track(1).rotation.add(0.0f, Quat::identity());
  clip.track(1).rotation.add(2.0f, from_axis_angle(Vec3::unit_z(), 1.0f));
  CHECK(clip.validate(s).is_ok());
  std::vector<Transform> out(s.bone_count());
  clip.sample(0.5f, false, s.bind_local(), out);
  CHECK_VEC_NEAR(out[1].translation, (Vec3{0.5f, 0, 0}), 1e-6f);
  CHECK_QUAT_NEAR(out[1].rotation, nlerp(Quat::identity(), from_axis_angle(Vec3::unit_z(), 1.0f), 0.25f), 1e-6f);
  CHECK(near_equal(out[0], s.bind_local()[0]));       // untracked bone keeps bind
  clip.sample(2.5f, true, s.bind_local(), out);       // wraps to 0.5
  CHECK_VEC_NEAR(out[1].translation, (Vec3{0.5f, 0, 0}), 1e-5f);
  clip.sample(-1.5f, true, s.bind_local(), out);      // wraps to 0.5
  CHECK_VEC_NEAR(out[1].translation, (Vec3{0.5f, 0, 0}), 1e-5f);
  clip.sample(9.0f, false, s.bind_local(), out);      // clamps
  CHECK_VEC_NEAR(out[1].translation, (Vec3{2, 0, 0}), 1e-6f);
  clip.interpolation = Interpolation::Step;
  clip.sample(1.9f, false, s.bind_local(), out);
  CHECK_VEC_NEAR(out[1].translation, (Vec3{0, 0, 0}), 1e-6f);

  AnimationClip bad("bad", 1.0f, s.bone_count());
  bad.track(1).translation.add(0.5f, {});
  bad.track(1).translation.add(0.5f, {});
  CHECK(bad.validate(s).code() == Errc::invalid_argument);
  AnimationClip late("late", 1.0f, s.bone_count());
  late.track(1).scale.add(3.0f, Vec3::one());
  CHECK(late.validate(s).code() == Errc::out_of_range);
  AnimationClip wrong("wrong", 1.0f, 7);
  CHECK(wrong.validate(s).code() == Errc::size_mismatch);
}

TEST_CASE("anim/procedural locomotion clips are valid loops on both bind styles") {
  for (auto style : {rigs::BindStyle::Identity, rigs::BindStyle::BoneAligned}) {
    const Skeleton s = rigs::humanoid(style);
    for (const auto& clip : {rigs::locomotion_clip(s, rigs::walk_params()), rigs::locomotion_clip(s, rigs::run_params()),
                             rigs::idle_clip(s)}) {
      CHECK(clip.validate(s).is_ok());
      std::vector<Transform> a(s.bone_count()), b(s.bone_count());
      clip.sample(0.0f, true, s.bind_local(), a);
      clip.sample(clip.duration() - 1e-4f, true, s.bind_local(), b);
      CHECK(max_pose_difference(a, b) < 2e-3f);
    }
  }
  // Both bind styles produce the same joint positions for the same clip time.
  const Skeleton a = rigs::humanoid(rigs::BindStyle::Identity), b = rigs::humanoid(rigs::BindStyle::BoneAligned);
  const AnimationClip ca = rigs::locomotion_clip(a, rigs::walk_params()), cb = rigs::locomotion_clip(b, rigs::walk_params());
  std::vector<Transform> la(a.bone_count()), lb(b.bone_count()), ma(a.bone_count()), mb(b.bone_count());
  ca.sample(0.37f, true, a.bind_local(), la);
  cb.sample(0.37f, true, b.bind_local(), lb);
  local_to_model(a, la, ma);
  local_to_model(b, lb, mb);
  for (std::size_t i = 0; i < ma.size(); ++i) CHECK_VEC_NEAR(ma[i].translation, mb[i].translation, 1e-4f);
}

TEST_CASE("anim/blend kernels: SIMD matches scalar, endpoints, aliasing, masks") {
  fdtest::Rng rng(21);
  const auto a = random_pose(rng, 97), b = random_pose(rng, 97);
  std::vector<Transform> fast(97), ref(97);
  for (float t : {0.0f, 0.2f, 0.5f, 0.77f, 1.0f}) {
    blend_poses(a, b, t, fast);
    blend_poses_scalar(a, b, t, ref);
    for (std::size_t i = 0; i < a.size(); ++i) CHECK(near_equal(fast[i], ref[i], 2e-6f));
  }
  blend_poses(a, b, 0.0f, fast);
  for (std::size_t i = 0; i < a.size(); ++i) CHECK(near_equal(fast[i], a[i], 1e-6f));
  blend_poses(a, b, 1.0f, fast);
  for (std::size_t i = 0; i < a.size(); ++i) CHECK(near_equal(fast[i], b[i], 1e-6f));
  auto inplace = a;
  blend_poses(inplace, b, 0.3f, inplace);
  blend_poses_scalar(a, b, 0.3f, ref);
  for (std::size_t i = 0; i < a.size(); ++i) CHECK(near_equal(inplace[i], ref[i], 2e-6f));

  const Skeleton s = rigs::humanoid();
  const auto pa = random_pose(rng, s.bone_count()), pb = random_pose(rng, s.bone_count());
  std::vector<Transform> m(s.bone_count());
  const BoneMask upper = BoneMask::subtree(s, s.find("spine_01"));
  blend_poses_masked(pa, pb, 1.0f, upper, m);
  CHECK(near_equal(m[static_cast<std::size_t>(s.find("hand_l"))], pb[static_cast<std::size_t>(s.find("hand_l"))]));
  CHECK(near_equal(m[static_cast<std::size_t>(s.find("calf_l"))], pa[static_cast<std::size_t>(s.find("calf_l"))]));
}

TEST_CASE("anim/additive round trip and weighting") {
  fdtest::Rng rng(22);
  const auto ref = random_pose(rng, 40), src = random_pose(rng, 40), other_base = random_pose(rng, 40);
  std::vector<Transform> delta(40), out(40);
  make_additive(src, ref, delta);
  apply_additive(ref, delta, 1.0f, BoneMask{}, out);
  for (std::size_t i = 0; i < out.size(); ++i) CHECK(near_equal(out[i], src[i], 2e-5f));
  apply_additive(other_base, delta, 0.0f, BoneMask{}, out);
  for (std::size_t i = 0; i < out.size(); ++i) CHECK(near_equal(out[i], other_base[i], 1e-6f));
  // The local rotation delta carries over to a different base.
  apply_additive(other_base, delta, 1.0f, BoneMask{}, out);
  for (std::size_t i = 0; i < out.size(); ++i) {
    CHECK_QUAT_NEAR(conjugate(other_base[i].rotation) * out[i].rotation, delta[i].rotation, 1e-5f);
  }
}

TEST_CASE("anim/pose accumulator") {
  fdtest::Rng rng(23);
  const auto a = random_pose(rng, 20), b = random_pose(rng, 20);
  PoseAccumulator acc;
  std::vector<Transform> out(20), ref(20);
  acc.reset(20);
  acc.add(a, 1.0f);
  acc.add(b, 1.0f);
  acc.finish(a, out);
  blend_poses_scalar(a, b, 0.5f, ref);
  for (std::size_t i = 0; i < out.size(); ++i) CHECK(near_equal(out[i], ref[i], 1e-5f));
  acc.reset(20);
  acc.add(a, 3.0f);
  acc.finish(b, out);
  for (std::size_t i = 0; i < out.size(); ++i) CHECK(near_equal(out[i], a[i], 1e-5f));
  acc.reset(20);
  acc.finish(b, out);
  for (std::size_t i = 0; i < out.size(); ++i) CHECK(near_equal(out[i], b[i], 1e-6f));
}

TEST_CASE("anim/blend space 1D weights, endpoints and phase sync") {
  const Skeleton s = rigs::humanoid();
  const AnimationClip walk = rigs::locomotion_clip(s, rigs::walk_params());
  const AnimationClip run = rigs::locomotion_clip(s, rigs::run_params());
  BlendSpace1D bs;
  bs.add(&walk, 1.4f);
  bs.add(&run, 4.0f);
  for (float p : {0.0f, 1.4f, 2.0f, 3.3f, 4.0f, 9.0f}) {
    bs.set_parameter(p);
    CHECK_NEAR(bs.weight(0) + bs.weight(1), 1.0f, 1e-6f);
  }
  bs.set_parameter(2.7f);
  CHECK_NEAR(bs.weight(1), 0.5f, 1e-5f);
  CHECK_NEAR(bs.duration(), 0.5f * (walk.duration() + run.duration()), 1e-5f);
  // Advancing by one weighted cycle returns to the same phase.
  bs.set_normalized_time(0.3f);
  const float d = bs.duration();
  for (int i = 0; i < 10; ++i) bs.advance(d / 10.0f);
  CHECK_NEAR(bs.normalized_time(), 0.3f, 1e-4f);
  // At an entry's position the output equals that clip at the same phase.
  bs.set_parameter(1.4f);
  std::vector<Transform> out(s.bone_count()), ref(s.bone_count());
  bs.evaluate(s, out);
  walk.sample(bs.normalized_time() * walk.duration(), true, s.bind_local(), ref);
  CHECK(max_pose_difference(out, ref) < 1e-5f);
}

TEST_CASE("anim/layer stack: masked override, timed blends and additive layers") {
  const Skeleton s = rigs::humanoid();
  const AnimationClip walk = rigs::locomotion_clip(s, rigs::walk_params());
  const AnimationClip idle = rigs::idle_clip(s);
  const AnimationClip lean = rigs::lean_pose_clip(s, 0.6f, 0.3f);
  ClipPlayer base(&walk), upper(&idle), lean_player(&lean);
  LayerStack stack(s);
  stack.add_layer({"base", &base, LayerMode::Override, {}, 1.0f, {}});
  const int up = stack.add_layer({"upper", &upper, LayerMode::Override, BoneMask::subtree(s, s.find("clavicle_l")), 0.0f, {}});
  const int add = stack.add_layer({"lean", &lean_player, LayerMode::Additive, {}, 0.0f, {}});
  CHECK(stack.find("lean") == add);
  CHECK(stack.name(up) == "upper");

  std::vector<Transform> out(s.bone_count()), ref(s.bone_count());
  stack.evaluate(out);
  base.evaluate(s, ref);
  CHECK(max_pose_difference(out, ref) < 1e-6f);

  stack.blend_to(up, 1.0f, 0.5f);
  stack.advance(0.25f);
  CHECK_NEAR(stack.weight(up), 0.5f, 1e-6f);
  stack.advance(0.25f);
  CHECK_NEAR(stack.weight(up), 1.0f, 1e-6f);
  stack.evaluate(out);
  std::vector<Transform> walk_pose(s.bone_count()), idle_pose(s.bone_count());
  base.evaluate(s, walk_pose);
  upper.evaluate(s, idle_pose);
  const auto hand = static_cast<std::size_t>(s.find("upperarm_l"));
  const auto calf = static_cast<std::size_t>(s.find("calf_l"));
  const auto hand_r = static_cast<std::size_t>(s.find("upperarm_r"));
  CHECK(near_equal(out[hand], idle_pose[hand], 1e-5f));     // masked in
  CHECK(near_equal(out[calf], walk_pose[calf], 1e-5f));     // masked out
  CHECK(near_equal(out[hand_r], walk_pose[hand_r], 1e-5f)); // other arm untouched

  stack.set_weight(add, 1.0f);
  stack.evaluate(out);
  const auto spine = static_cast<std::size_t>(s.find("spine_02"));
  const Quat expected_delta = conjugate(s.bind_local()[spine].rotation) *
                              rigs::bind_relative_rotation(s, s.find("spine_02"),
                                                           from_axis_angle(Vec3::unit_y(), 0.1f) *
                                                               from_axis_angle(Vec3::unit_x(), 0.2f));
  CHECK_QUAT_NEAR(conjugate(walk_pose[spine].rotation) * out[spine].rotation, expected_delta, 1e-5f);
  CHECK(near_equal(out[calf], walk_pose[calf], 1e-5f));  // lean only touches the spine
}

TEST_CASE("anim/state machine transitions, phase sync and pop-free interruption") {
  const Skeleton s = rigs::humanoid(rigs::BindStyle::BoneAligned);
  const AnimationClip idle = rigs::idle_clip(s);
  const AnimationClip walk = rigs::locomotion_clip(s, rigs::walk_params());
  const AnimationClip run = rigs::locomotion_clip(s, rigs::run_params());
  StateMachine sm;
  const StateId si = sm.add_state("idle", std::make_unique<ClipPlayer>(&idle));
  const StateId sw = sm.add_state("walk", std::make_unique<ClipPlayer>(&walk));
  const StateId sr = sm.add_state("run", std::make_unique<ClipPlayer>(&run));
  CHECK(sm.find_state("run") == sr);
  CHECK(sm.current_state() == si);
  auto speed_above = [](float v) { return [v](const Parameters& p) { return p.get("speed") > v; }; };
  auto speed_below = [](float v) { return [v](const Parameters& p) { return p.get("speed") <= v; }; };
  sm.add_transition({si, sw, 0.3f, speed_above(0.1f), 0, false, true});
  sm.add_transition({sw, sr, 0.25f, speed_above(2.5f), 0, true, true});
  sm.add_transition({kAnyState, si, 0.4f, speed_below(0.1f), 0, false, true});

  std::vector<Transform> out(s.bone_count()), prev(s.bone_count()), target(s.bone_count());
  const float dt = 1.0f / 60.0f;
  sm.evaluate(s, out);
  sm.params().set("speed", 1.0f);
  sm.advance(dt);
  CHECK(sm.current_state() == sw);
  CHECK(sm.in_transition());
  for (int i = 0; i < 30; ++i) {
    sm.advance(dt);
    sm.evaluate(s, out);
  }
  CHECK(!sm.in_transition());
  sm.state_source(sw).evaluate(s, target);
  CHECK(max_pose_difference(out, target) < 1e-6f);

  // walk -> run keeps phase.
  const float phase = sm.state_source(sw).normalized_time();
  sm.params().set("speed", 3.0f);
  sm.advance(0.0f);
  CHECK(sm.current_state() == sr);
  CHECK_NEAR(sm.state_source(sr).normalized_time(), phase, 1e-5f);

  // Interrupt half-way (run -> idle via any-state): the output must not jump.
  for (int i = 0; i < 6; ++i) {
    sm.advance(dt);
    sm.evaluate(s, out);
  }
  CHECK(sm.in_transition());
  prev = out;
  sm.params().set("speed", 0.0f);
  sm.advance(0.0f);
  CHECK(sm.current_state() == si);
  sm.evaluate(s, out);
  CHECK(max_pose_difference(out, prev) < 1e-5f);  // zero-time step: identical to last frame
  float worst = 0.0f;
  for (int i = 0; i < 40; ++i) {
    prev = out;
    sm.advance(dt);
    sm.evaluate(s, out);
    worst = std::max(worst, max_pose_difference(out, prev));
  }
  CHECK(worst < 0.12f);  // largest per-frame change stays small (radians or metres)
  CHECK(!sm.in_transition());
}
