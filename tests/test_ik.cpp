#include <algorithm>

#include "fd/ik/ik_rig.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd_test.hpp"
#include "test_util.hpp"

using namespace fd;
using namespace fd::ik;

namespace {

struct Rig {
  Skeleton s;
  Pose pose;
  std::vector<Transform> model;
  explicit Rig(Skeleton sk) : s(std::move(sk)), pose(Pose::bind(s)), model(s.bone_count()) { local_to_model(s, pose.local, model); }
  void reset() {
    pose = Pose::bind(s);
    local_to_model(s, pose.local, model);
  }
  Vec3 pos(BoneIndex b) const { return model[static_cast<std::size_t>(b)].translation; }
  Vec3 pos(const char* n) const { return pos(s.find(n)); }
};

bool pose_finite(const Rig& r) {
  for (const auto& t : r.pose.local) {
    if (!is_finite(t)) return false;
  }
  return validate_pose(r.s, r.pose.local).is_ok();
}

}  // namespace

TEST_CASE("ik/two-bone reaches random targets on both bind styles") {
  for (auto style : {rigs::BindStyle::Identity, rigs::BindStyle::BoneAligned}) {
    Rig r(rigs::humanoid(style));
    const BoneIndex a = r.s.find("thigh_l"), b = r.s.find("calf_l"), c = r.s.find("foot_l");
    const float l1 = distance(r.pos(a), r.pos(b)), l2 = distance(r.pos(b), r.pos(c));
    fdtest::Rng rng(31);
    float worst = 0.0f;
    for (int i = 0; i < 500; ++i) {
      r.reset();
      const Quat foot_rot = r.model[static_cast<std::size_t>(c)].rotation;
      const float d = rng.uniform(std::fabs(l1 - l2) + 0.05f, (l1 + l2) * 0.98f);
      const Vec3 target = r.pos(a) + rng.unit_vector() * d;
      const SolveResult res = solve_two_bone(r.s, a, b, c, target, {}, r.pose.local, r.model);
      worst = std::max(worst, res.error);
      CHECK(res.reachable);
      CHECK_NEAR(distance(r.pos(a), r.pos(b)), l1, 1e-4f);
      CHECK_NEAR(distance(r.pos(b), r.pos(c)), l2, 1e-4f);
      CHECK_QUAT_NEAR(r.model[static_cast<std::size_t>(c)].rotation, foot_rot, 1e-4f);
    }
    CHECK(worst < 1e-4f);
    CHECK(pose_finite(r));
  }
}

TEST_CASE("ik/two-bone unreachable, soft reach, weight, tip rotation") {
  Rig r(rigs::humanoid(rigs::BindStyle::BoneAligned));
  const BoneIndex a = r.s.find("upperarm_r"), b = r.s.find("lowerarm_r"), c = r.s.find("hand_r");
  const float reach = distance(r.pos(a), r.pos(b)) + distance(r.pos(b), r.pos(c));
  const Vec3 far = r.pos(a) + Vec3{-3.0f, 0.5f, 1.0f};
  SolveResult res = solve_two_bone(r.s, a, b, c, far, {}, r.pose.local, r.model);
  CHECK(!res.reachable);
  CHECK_NEAR(res.error, distance(far, r.pos(a)) - reach, 2e-3f);
  CHECK_NEAR(dot(normalize(r.pos(c) - r.pos(a)), normalize(far - r.pos(a))), 1.0f, 1e-4f);

  // Soft reach: tip moves continuously as the target crosses full extension.
  TwoBoneParams soft;
  soft.softness = 0.1f;
  Vec3 prev{};
  float max_jump = 0.0f;
  const Vec3 dir = normalize(Vec3{-1, -0.3f, 0.4f});
  for (int i = 0; i <= 200; ++i) {
    r.reset();
    const Vec3 t = r.pos(a) + dir * (reach * (0.7f + 0.5f * static_cast<float>(i) / 200.0f));
    solve_two_bone(r.s, a, b, c, t, soft, r.pose.local, r.model);
    if (i > 0) max_jump = std::max(max_jump, distance(r.pos(c), prev));
    prev = r.pos(c);
  }
  CHECK(max_jump < reach * 0.5f / 200.0f * 1.5f);  // never faster than the target itself (+50%)
  CHECK(distance(prev, r.pos(a)) < reach);          // softly short of full extension

  // Weight 0 leaves the pose untouched; weight 0.5 lands in between.
  r.reset();
  const Pose before = r.pose;
  TwoBoneParams w0;
  w0.weight = 0.0f;
  solve_two_bone(r.s, a, b, c, r.pos(a) + Vec3{-0.2f, -0.3f, 0.2f}, w0, r.pose.local, r.model);
  for (std::size_t i = 0; i < before.size(); ++i) CHECK(near_equal(before.local[i], r.pose.local[i], 1e-6f));
  r.reset();
  const Vec3 start = r.pos(c), goal = r.pos(a) + Vec3{-0.2f, -0.3f, 0.3f};
  TwoBoneParams half;
  half.weight = 0.5f;
  solve_two_bone(r.s, a, b, c, goal, half, r.pose.local, r.model);
  CHECK(distance(r.pos(c), goal) < distance(start, goal));
  CHECK(distance(r.pos(c), goal) > 1e-3f);

  // Tip rotation is applied exactly.
  r.reset();
  TwoBoneParams tipped;
  tipped.tip_rotation = from_axis_angle(Vec3::unit_y(), 1.0f);
  solve_two_bone(r.s, a, b, c, goal, tipped, r.pose.local, r.model);
  CHECK_QUAT_NEAR(r.model[static_cast<std::size_t>(c)].rotation, *tipped.tip_rotation, 1e-5f);
}

TEST_CASE("ik/two-bone pole vector and straight-limb bend hint") {
  Rig r(rigs::humanoid(rigs::BindStyle::Identity));
  const BoneIndex a = r.s.find("thigh_l"), b = r.s.find("calf_l"), c = r.s.find("foot_l");
  fdtest::Rng rng(32);
  for (int i = 0; i < 200; ++i) {
    r.reset();
    const Vec3 target = r.pos(a) + Vec3{rng.uniform(-0.2f, 0.2f), rng.uniform(-0.75f, -0.4f), rng.uniform(-0.2f, 0.3f)};
    const Vec3 pole = r.pos(a) + rng.unit_vector() * 2.0f;
    TwoBoneParams p;
    p.pole = pole;
    const SolveResult res = solve_two_bone(r.s, a, b, c, target, p, r.pose.local, r.model);
    CHECK(res.error < 1e-4f);
    const Vec3 dir = normalize(target - r.pos(a));
    const Vec3 knee = reject(r.pos(b) - r.pos(a), dir), want = reject(pole - r.pos(a), dir);
    if (length(knee) > 1e-3f && length(want) > 1e-3f) CHECK(dot(normalize(knee), normalize(want)) > 0.999f);
  }
  // Perfectly straight two-segment chain: the bend hint decides the direction.
  Rig line(rigs::chain(2, 0.5f, -Vec3::unit_y()));
  TwoBoneParams hint;
  hint.bend_hint = Vec3::unit_z();
  const SolveResult res = solve_two_bone(line.s, 0, 1, 2, Vec3{0, -0.7f, 0}, hint, line.pose.local, line.model);
  CHECK(res.error < 1e-4f);
  CHECK(line.pos(1).z > 0.1f);
  // Target exactly at the root and a NaN target must not poison the pose.
  line.reset();
  solve_two_bone(line.s, 0, 1, 2, Vec3{0, 0, 0}, hint, line.pose.local, line.model);
  CHECK(pose_finite(line));
  const SolveResult nan_res = solve_two_bone(line.s, 0, 1, 2, Vec3{std::nanf(""), 0, 0}, hint, line.pose.local, line.model);
  CHECK(!nan_res.reachable);
  CHECK(pose_finite(line));
  // Bones that are not an ancestor path are rejected without changes.
  Rig h(rigs::humanoid());
  const Pose before = h.pose;
  solve_two_bone(h.s, h.s.find("thigh_l"), h.s.find("calf_r"), h.s.find("foot_l"), Vec3{}, {}, h.pose.local, h.model);
  for (std::size_t i = 0; i < before.size(); ++i) CHECK(near_equal(before.local[i], h.pose.local[i], 0.0f));
}

TEST_CASE("ik/fabrik and ccd converge on long chains") {
  Rig r(rigs::chain(8, 0.25f));
  const auto chain = Chain::from_names(r.s, "root", "bone_8");
  REQUIRE(chain.has_value());
  FabrikSolver fabrik;
  CcdSolver ccd;
  fdtest::Rng rng(33);
  int fabrik_iters = 0, ccd_iters = 0, fabrik_ok = 0, ccd_ok = 0;
  const int kTrials = 200;
  for (int i = 0; i < kTrials; ++i) {
    const Vec3 target = rng.unit_vector() * rng.uniform(0.3f, 1.9f);
    ChainSolveParams p;
    p.max_iterations = 60;
    r.reset();
    SolveResult fr = fabrik.solve(r.s, *chain, target, p, r.pose.local, r.model);
    CHECK(pose_finite(r));
    for (int k = 1; k <= 8; ++k) {
      CHECK_NEAR(distance(r.pos(static_cast<BoneIndex>(k - 1)), r.pos(static_cast<BoneIndex>(k))), 0.25f, 1e-4f);
    }
    fabrik_iters += fr.iterations;
    fabrik_ok += fr.converged ? 1 : 0;
    r.reset();
    p.max_iterations = 200;
    SolveResult cr = ccd.solve(r.s, *chain, target, p, r.pose.local, r.model);
    CHECK(pose_finite(r));
    ccd_iters += cr.iterations;
    ccd_ok += cr.converged ? 1 : 0;
  }
  CHECK(fabrik_ok == kTrials);
  CHECK(ccd_ok >= kTrials * 95 / 100);
  std::printf("    fabrik mean iterations %.1f, ccd mean iterations %.1f, ccd converged %d/%d\n",
              static_cast<double>(fabrik_iters) / kTrials, static_cast<double>(ccd_iters) / kTrials, ccd_ok, kTrials);
  // Unreachable: chain points straight at the target.
  r.reset();
  ChainSolveParams p;
  const SolveResult far = fabrik.solve(r.s, *chain, Vec3{5, 5, 0}, p, r.pose.local, r.model);
  CHECK(!far.reachable);
  CHECK_NEAR(dot(normalize(r.pos(8)), normalize(Vec3{5, 5, 0})), 1.0f, 1e-4f);
}

TEST_CASE("ik/joint limits hold for FABRIK and CCD") {
  // Hinge-limited finger-like chain.
  Rig r(rigs::chain(4, 0.04f, Vec3::unit_x()));
  const auto chain = *Chain::from_names(r.s, "root", "bone_4");
  std::vector<JointLimit> hinge(chain.size(), JointLimit::hinge(Vec3::unit_z(), 0.0f, deg_to_rad(95.0f)));
  std::vector<JointLimit> cone(chain.size(), JointLimit::cone(Vec3::unit_x(), deg_to_rad(35.0f), -0.2f, 0.2f));
  CcdSolver ccd;
  FabrikSolver fabrik;
  fdtest::Rng rng(34);
  for (int i = 0; i < 200; ++i) {
    const Vec3 target{rng.uniform(-0.1f, 0.16f), rng.uniform(-0.05f, 0.16f), rng.uniform(-0.05f, 0.05f)};
    for (int mode = 0; mode < 3; ++mode) {
      r.reset();
      ChainSolveParams p;
      p.max_iterations = 40;
      p.limits = mode == 2 ? std::span<const JointLimit>(cone) : std::span<const JointLimit>(hinge);
      if (mode == 1) {
        fabrik.solve(r.s, chain, target, p, r.pose.local, r.model);
      } else {
        ccd.solve(r.s, chain, target, p, r.pose.local, r.model);
      }
      for (std::size_t j = 0; j < chain.size(); ++j) {
        const auto b = static_cast<std::size_t>(chain.bones[j]);
        CHECK(p.limits[j].satisfied(r.pose.local[b].rotation, r.s.bind_local()[b].rotation));
      }
      CHECK(pose_finite(r));
    }
  }
  // A hinge keeps the chain in its plane: every joint stays at z = 0.
  r.reset();
  ChainSolveParams p;
  p.limits = hinge;
  ccd.solve(r.s, chain, Vec3{0.05f, 0.08f, 0.04f}, p, r.pose.local, r.model);
  for (int k = 0; k <= 4; ++k) CHECK_NEAR(r.pos(static_cast<BoneIndex>(k)).z, 0.0f, 1e-5f);
  // Limit maths directly.
  const JointLimit h = JointLimit::hinge(Vec3::unit_z(), -0.5f, 0.5f);
  CHECK_NEAR(angle(h.apply(from_axis_angle(Vec3::unit_z(), 1.2f), Quat::identity())), 0.5f, 1e-5f);
  CHECK_QUAT_NEAR(h.apply(from_axis_angle(Vec3::unit_x(), 0.7f), Quat::identity()), Quat::identity(), 1e-5f);
  const JointLimit cn = JointLimit::cone(Vec3::unit_y(), 0.3f);
  CHECK_NEAR(angle(cn.apply(from_axis_angle(Vec3::unit_x(), 1.0f), Quat::identity())), 0.3f, 1e-4f);
}

TEST_CASE("ik/fabrik pole bends a quadruped leg towards the pole") {
  Rig r(rigs::quadruped(rigs::BindStyle::BoneAligned));
  const auto chain = *Chain::from_names(r.s, "hind_upper_l", "hind_paw_l");
  FabrikSolver fabrik;
  ChainSolveParams p;
  p.max_iterations = 40;
  for (const Vec3 pole_dir : {Vec3{0, 0, 2}, Vec3{0, 0, -2}}) {
    r.reset();
    const Vec3 target = r.pos("hind_paw_l") + Vec3{0, 0.12f, 0.05f};
    p.pole = r.pos("hind_upper_l") + pole_dir;
    const SolveResult res = fabrik.solve(r.s, chain, target, p, r.pose.local, r.model);
    CHECK(res.error < 5e-3f);
    const Vec3 hip = r.pos("hind_upper_l"), paw = r.pos("hind_paw_l");
    const Vec3 axis = normalize(paw - hip);
    const Vec3 knee_off = reject(r.pos("hind_lower_l") - hip, axis);
    CHECK(dot(knee_off, reject(pole_dir, axis)) > 0.0f);
  }
}

TEST_CASE("ik/rig solves multiple world-space goals with priorities and passes") {
  Rig r(rigs::humanoid(rigs::BindStyle::BoneAligned));
  IKRig rig;
  Goal left;
  left.name = "foot_l";
  left.chain = *Chain::from_names(r.s, "thigh_l", "foot_l");
  left.space = Space::World;
  Goal right = left;
  right.name = "foot_r";
  right.chain = *Chain::from_names(r.s, "thigh_r", "foot_r");
  Goal hand;
  hand.name = "hand";
  hand.solver = SolverType::Fabrik;
  hand.chain = *Chain::from_names(r.s, "spine_01", "hand_r");
  hand.space = Space::World;
  REQUIRE(rig.add_goal(r.s, left).has_value());
  REQUIRE(rig.add_goal(r.s, right).has_value());
  REQUIRE(rig.add_goal(r.s, hand).has_value());
  CHECK(rig.add_goal(r.s, left).status().code() == Errc::already_exists);
  Goal bad = left;
  bad.name = "bad";
  bad.chain.bones = {r.s.find("foot_l"), r.s.find("thigh_l"), r.s.find("calf_l")};
  CHECK(rig.add_goal(r.s, bad).status().code() == Errc::bad_hierarchy);

  const Transform world{from_axis_angle(Vec3::unit_y(), 0.8f), Vec3{3, 0.5f, -2}, Vec3::one()};
  PoseContext ctx{&r.s, r.pose.local, r.model, world, 1.0f / 60.0f};
  const Vec3 lf = ctx.bone_world_position(r.s.find("foot_l")) + Vec3{0.05f, 0.15f, 0.1f};
  const Vec3 rf = ctx.bone_world_position(r.s.find("foot_r")) + Vec3{0.0f, 0.05f, -0.1f};
  const Vec3 hd = ctx.bone_world_position(r.s.find("spine_03")) + rotate(world.rotation, Vec3{-0.2f, -0.1f, 0.4f});
  rig.goal(0).target = lf;
  rig.goal(1).target = rf;
  rig.goal(2).target = hd;
  ModifierPipeline pipe;
  pipe.add(&rig);
  pipe.run(ctx);
  CHECK(distance(ctx.bone_world_position(r.s.find("foot_l")), lf) < 1e-4f);
  CHECK(distance(ctx.bone_world_position(r.s.find("foot_r")), rf) < 1e-4f);
  CHECK(distance(ctx.bone_world_position(r.s.find("hand_r")), hd) < 2e-3f);
  CHECK(rig.goal(2).last_result.converged);
  CHECK(pose_finite(r));
  // Model-space consistency after the pipeline.
  std::vector<Transform> check(r.s.bone_count());
  local_to_model(r.s, r.pose.local, check);
  for (std::size_t i = 0; i < check.size(); ++i) CHECK(near_equal(check[i], r.model[i], 1e-5f));
}

TEST_CASE("ik/fuzz: random poses, targets and poles never produce invalid poses") {
  Rig r(rigs::humanoid(rigs::BindStyle::BoneAligned));
  fdtest::Rng rng(35);
  FabrikSolver fabrik;
  CcdSolver ccd;
  const auto spine = *Chain::from_names(r.s, "pelvis", "head");
  for (int i = 0; i < 300; ++i) {
    for (auto& t : r.pose.local) t.rotation = normalize(t.rotation * from_axis_angle(rng.unit_vector(), rng.uniform(-0.5f, 0.5f)));
    local_to_model(r.s, r.pose.local, r.model);
    const Vec3 target = rng.vec(-3, 3);
    TwoBoneParams p;
    if (i % 2) p.pole = rng.vec(-3, 3);
    p.softness = rng.uniform(0.0f, 0.2f);
    solve_two_bone(r.s, r.s.find("upperarm_l"), r.s.find("lowerarm_l"), r.s.find("hand_l"), target, p, r.pose.local, r.model);
    ChainSolveParams cp;
    if (i % 3 == 0) cp.pole = rng.vec(-3, 3);
    fabrik.solve(r.s, spine, rng.vec(-2, 2), cp, r.pose.local, r.model);
    ccd.solve(r.s, spine, rng.vec(-2, 2), cp, r.pose.local, r.model);
    REQUIRE(pose_finite(r));
  }
}
