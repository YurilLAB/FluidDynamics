#include <algorithm>
#include <cstring>

#include "fd/io/test_rigs.hpp"
#include "fd/physics/physical_animation.hpp"
#include "fd/procedural/balance.hpp"
#include "fd_test.hpp"
#include "test_util.hpp"

using namespace fd;
using namespace fd::phys;

namespace {

BoneMask body_mask(const Skeleton& s) {
  BoneMask m = BoneMask::uniform(s, 1.0f);
  for (std::size_t i = 0; i < s.bone_count(); ++i) {
    const std::string& n = s.name(static_cast<BoneIndex>(i));
    if (n == "root" || n.find("thumb") != std::string::npos || n.find("index") != std::string::npos ||
        n.find("middle") != std::string::npos || n.find("_end") != std::string::npos) {
      m.set(static_cast<BoneIndex>(i), 0.0f);
    }
  }
  return m;
}

struct Sim {
  Skeleton s = rigs::humanoid(rigs::BindStyle::BoneAligned);
  Pose pose = Pose::bind(s);
  std::vector<Transform> model = std::vector<Transform>(s.bone_count());
  std::vector<Transform> anim_model = std::vector<Transform>(s.bone_count());
  proc::PlaneGround ground;
  PhysicalAnimation phys{s, body_mask(s), proc::default_masses(s)};
  Transform world = Transform::identity();
  Sim() {
    phys.ground = &ground;
    local_to_model(s, s.bind_local(), anim_model);
  }
  void step(float dt = 1.0f / 60.0f) {
    pose = Pose::bind(s);
    local_to_model(s, pose.local, model);
    PoseContext ctx{&s, pose.local, model, world, dt};
    phys.apply(ctx);
  }
  Vec3 pos(const char* n) const { return model[static_cast<std::size_t>(s.find(n))].translation; }
  Vec3 anim(const char* n) const { return anim_model[static_cast<std::size_t>(s.find(n))].translation; }
};

}  // namespace

TEST_CASE("physics/zero physics weight leaves the animation untouched") {
  Sim sim;
  sim.phys.set_base_weights(BoneMask{});  // empty = no physics, not a full ragdoll
  for (int i = 0; i < 20; ++i) sim.step();
  for (std::size_t i = 0; i < sim.model.size(); ++i) CHECK(near_equal(sim.model[i], sim.anim_model[i], 1e-6f));
  CHECK(sim.phys.ragdoll.particles().size() == 24);  // 50 bones - root, head_end, 24 finger bones
}

TEST_CASE("physics/full ragdoll falls, lands and settles with rigid bones") {
  Sim sim;
  sim.phys.go_limp(true);
  for (int i = 0; i < 240; ++i) sim.step();
  const Ragdoll& r = sim.phys.ragdoll;
  for (const RagdollParticle& p : r.particles()) CHECK(p.x.y >= p.radius - 2e-3f);
  float max_speed = 0.0f;
  for (const RagdollParticle& p : r.particles()) max_speed = std::max(max_speed, length(p.v));
  CHECK(max_speed < 0.05f);
  CHECK(r.constraint_error() < 2e-3f);
  CHECK(sim.pos("head").y < 0.5f);  // collapsed onto the ground
  CHECK(validate_pose(sim.s, sim.pose.local).is_ok());
  std::printf("    settled: max particle speed %.4f m/s, kinetic energy %.4f J, worst bone length error %.2f mm\n",
              static_cast<double>(max_speed), static_cast<double>(r.kinetic_energy()), static_cast<double>(r.constraint_error() * 1000.0f));
}

TEST_CASE("physics/partial ragdoll: a loose arm reacts while the legs keep the animation") {
  Sim sim;
  sim.phys.set_base_weights(BoneMask::subtree(sim.s, sim.s.find("clavicle_l")));
  for (int i = 0; i < 10; ++i) sim.step();
  sim.phys.hit(sim.s.find("hand_l"), {0.0f, 0.0f, 6.0f}, 1.0f, 0, 0.5f);
  float max_hand = 0.0f;
  for (int i = 0; i < 30; ++i) {
    sim.step();
    max_hand = std::max(max_hand, distance(sim.pos("hand_l"), sim.anim("hand_l")));
    CHECK_VEC_NEAR(sim.pos("foot_l"), sim.anim("foot_l"), 1e-5f);
    CHECK_VEC_NEAR(sim.pos("hand_r"), sim.anim("hand_r"), 1e-5f);
  }
  CHECK(max_hand > 0.1f);
  CHECK(sim.phys.ragdoll.constraint_error() < 2e-3f);
}

TEST_CASE("physics/hit reaction then recovery back into the animation") {
  Sim sim;
  for (int i = 0; i < 5; ++i) sim.step();
  sim.phys.hit(sim.s.find("spine_03"), {0.0f, 0.0f, -25.0f}, 1.0f, 3, 0.6f);
  float max_head = 0.0f;
  for (int i = 0; i < 15; ++i) {
    sim.step();
    max_head = std::max(max_head, distance(sim.pos("head"), sim.anim("head")));
  }
  CHECK(max_head > 0.02f);
  CHECK(sim.phys.physics_weight(sim.s.find("spine_03")) > 0.0f);
  for (int i = 0; i < 120; ++i) sim.step();
  CHECK(sim.phys.physics_weight(sim.s.find("spine_03")) == 0.0f);
  for (std::size_t i = 0; i < sim.model.size(); ++i) CHECK(near_equal(sim.model[i], sim.anim_model[i], 1e-5f));
}

TEST_CASE("physics/colliders push particles out") {
  Sim sim;
  sim.phys.spheres.push_back({{0.0f, 0.4f, 0.3f}, 0.35f});
  sim.phys.go_limp(true);
  for (int i = 0; i < 180; ++i) sim.step();
  for (const RagdollParticle& p : sim.phys.ragdoll.particles()) {
    CHECK(distance(p.x, sim.phys.spheres[0].center) >= sim.phys.spheres[0].radius + p.radius - 2e-3f);
  }
}

TEST_CASE("physics/deterministic and stable under frame spikes and huge impulses") {
  auto run = [](bool abuse) {
    Sim sim;
    sim.phys.set_base_weights(BoneMask::uniform(sim.s, 0.3f));
    for (int i = 0; i < 120; ++i) {
      if (i % 25 == 0) sim.phys.hit(sim.s.find(i % 50 ? "hand_r" : "head"), {abuse ? 1e4f : 8.0f, 2.0f, -3.0f});
      sim.step(abuse && i % 17 == 0 ? 0.5f : 1.0f / 60.0f);
    }
    std::vector<Vec3> xs;
    for (const RagdollParticle& p : sim.phys.ragdoll.particles()) xs.push_back(p.x);
    return std::make_pair(xs, sim.pose.local);
  };
  const auto a = run(false), b = run(false);
  CHECK(std::memcmp(a.first.data(), b.first.data(), a.first.size() * sizeof(Vec3)) == 0);
  CHECK(std::memcmp(a.second.data(), b.second.data(), a.second.size() * sizeof(Transform)) == 0);
  const auto c = run(true);
  bool sane = true;
  for (const Vec3& x : c.first) sane = sane && is_finite(x) && length(x) < 1e3f;
  CHECK(sane);
  for (const Transform& t : c.second) CHECK(is_finite(t));
}
