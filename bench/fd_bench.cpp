// FluidDynamics benchmarks: repeatable scenarios measuring accuracy, convergence, frame cost,
// scaling, memory and stability. Every scenario uses fixed seeds and fixed time steps, so two
// runs on the same build differ only in timing.
//
//   fd_bench [--quick] [--json results.json]
//
// Timings are medians of several repetitions; "ns/op" is per solve / per pose / per search.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <memory>
#include <new>
#include <string>
#include <vector>

#include "fd/anim/layer_stack.hpp"
#include "fd/anim/state_machine.hpp"
#include "fd/attach/attachment.hpp"
#include "fd/core/job_system.hpp"
#include "fd/core/simd.hpp"
#include "fd/ik/ik_rig.hpp"
#include "fd/interaction/grip.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd/motion/motion_matching.hpp"
#include "fd/physics/physical_animation.hpp"
#include "fd/procedural/aim.hpp"
#include "fd/procedural/balance.hpp"
#include "fd/procedural/foot_placement.hpp"
#include "fd/procedural/locomotion.hpp"

// ---- allocation accounting -------------------------------------------------------------------
namespace {
std::atomic<long long> g_alloc_count{0};
std::atomic<long long> g_alloc_bytes{0};
}  // namespace

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
#endif
void* operator new(std::size_t n) {
  ++g_alloc_count;
  g_alloc_bytes += static_cast<long long>(n);
  if (void* p = std::malloc(n == 0 ? 1 : n)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

using namespace fd;
using Clock = std::chrono::steady_clock;

namespace {

bool g_quick = false;
std::string g_json;  // accumulated "key": value pairs

void record(const std::string& key, double value) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.6g", value);
  if (!g_json.empty()) g_json += ",\n";
  g_json += "  \"" + key + "\": " + buf;
}

class Rng {
 public:
  explicit Rng(std::uint64_t s) : s_(s) {}
  float uniform(float lo = 0.0f, float hi = 1.0f) {
    s_ ^= s_ << 13;
    s_ ^= s_ >> 7;
    s_ ^= s_ << 17;
    return lo + (hi - lo) * static_cast<float>(s_ >> 40) / static_cast<float>(1ull << 24);
  }
  Vec3 unit() {
    for (;;) {
      const Vec3 v{uniform(-1, 1), uniform(-1, 1), uniform(-1, 1)};
      const float l = length_sq(v);
      if (l > 0.01f && l <= 1.0f) return v / std::sqrt(l);
    }
  }

 private:
  std::uint64_t s_;
};

/// Median wall time in nanoseconds of `reps` runs of fn.
double median_ns(int reps, const std::function<void()>& fn) {
  std::vector<double> t;
  for (int i = 0; i < reps; ++i) {
    const auto a = Clock::now();
    fn();
    t.push_back(std::chrono::duration<double, std::nano>(Clock::now() - a).count());
  }
  std::sort(t.begin(), t.end());
  return t[t.size() / 2];
}

void header(const char* name) { std::printf("\n== %s\n", name); }

/// Ragdoll bones: the body without the root locator, fingers and end bones (fingers belong to
/// the grip solver; 2-3 cm links only add noise to a ragdoll).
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

// ---- a complete character, as a game would assemble it --------------------------------------
struct Character {
  const Skeleton* s;
  const anim::AnimationClip* clips[3];
  anim::StateMachine sm;
  anim::BlendSpace1D* blend = nullptr;
  std::unique_ptr<anim::LayerStack> layers;
  std::vector<proc::LegSetup> legs;
  std::unique_ptr<proc::FootPlacement> feet;
  std::unique_ptr<proc::BalanceModifier> balance;
  std::unique_ptr<proc::LeanModifier> lean;
  std::unique_ptr<proc::AimModifier> aim;
  ik::IKRig ikrig;
  std::unique_ptr<phys::PhysicalAnimation> physics;
  ModifierPipeline pipe;
  proc::LocomotionController controller;
  std::vector<Transform> local, model;
  Transform world;
  int frame = 0;
  float phase;

  Character(const Skeleton& sk, const anim::AnimationClip* idle, const anim::AnimationClip* walk,
            const anim::AnimationClip* run, const proc::GroundQuery* ground, bool with_physics, float phase0)
      : s(&sk), clips{idle, walk, run}, phase(phase0) {
    auto b = [&](const char* n) { return s->find(n); };
    sm.add_state("idle", std::make_unique<anim::ClipPlayer>(idle));
    auto bs = std::make_unique<anim::BlendSpace1D>();
    bs->add(walk, 1.4f);
    bs->add(run, 3.5f);
    blend = bs.get();
    sm.add_state("move", std::move(bs));
    sm.add_transition({0, 1, 0.25f, [](const anim::Parameters& p) { return p.get("speed") > 0.2f; }, 0, true, true});
    sm.add_transition({1, 0, 0.3f, [](const anim::Parameters& p) { return p.get("speed") <= 0.2f; }, 0, false, true});
    layers = std::make_unique<anim::LayerStack>(sk);
    layers->add_layer({"base", &sm, anim::LayerMode::Override, {}, 1.0f, {}});
    legs = {{b("thigh_l"), b("calf_l"), b("foot_l"), 0.08f, Vec3::unit_z()},
            {b("thigh_r"), b("calf_r"), b("foot_r"), 0.08f, Vec3::unit_z()}};
    feet = std::make_unique<proc::FootPlacement>(b("pelvis"), legs, ground);
    balance = std::make_unique<proc::BalanceModifier>(sk, b("pelvis"),
                                                      std::vector<BoneIndex>{b("foot_l"), b("ball_l"), b("foot_r"), b("ball_r")}, legs);
    lean = std::make_unique<proc::LeanModifier>(std::vector<BoneIndex>{b("spine_01"), b("spine_02")}, std::vector<float>{0.5f, 0.5f});
    aim = std::make_unique<proc::AimModifier>(
        std::vector<BoneIndex>{b("spine_02"), b("spine_03"), b("neck"), b("head")}, std::vector<float>{1, 1, 1, 1}, b("head"),
        rotate(conjugate(sk.bind_model()[static_cast<std::size_t>(b("head"))].rotation), Vec3::unit_z()));
    ik::Goal reach;
    reach.name = "reach";
    reach.solver = ik::SolverType::TwoBone;
    reach.chain = *ik::Chain::from_names(sk, "upperarm_l", "hand_l");
    reach.weight = 0.6f;
    (void)ikrig.add_goal(sk, reach);
    pipe.add(lean.get());
    pipe.add(balance.get());
    pipe.add(feet.get());
    pipe.add(&ikrig);
    pipe.add(aim.get());
    if (with_physics) {
      physics = std::make_unique<phys::PhysicalAnimation>(sk, body_mask(sk), proc::default_masses(sk));
      physics->ground = ground;
      physics->set_base_weights(BoneMask::subtree(sk, b("clavicle_r"), 0.3f));
      pipe.add(physics.get());
    }
    local.resize(sk.bone_count());
    model.resize(sk.bone_count());
    controller.teleport({phase * 3.0f, 0, phase * 2.0f}, phase);
  }

  void step(float dt, const proc::HeightfieldGround& ground) {
    const float t = static_cast<float>(frame++) * dt + phase;
    const float speed = std::fmod(t, 6.0f) < 3.0f ? 1.2f + std::sin(t) : 3.2f;
    controller.update({std::sin(t * 0.3f) * speed, 0, std::cos(t * 0.3f) * speed}, t * 0.3f, dt);
    sm.params().set("speed", length(controller.velocity));
    blend->set_parameter(length(controller.velocity));
    layers->advance(dt);
    layers->evaluate(local);
    local_to_model(*s, local, model);
    world = controller.root();
    world.translation.y = ground.height(world.translation.x, world.translation.z);
    lean->acceleration = controller.acceleration;
    aim->target = world.translation + Vec3{std::sin(t) * 4.0f, 1.6f, 5.0f};
    ikrig.goal(0).target = transform_point(world, Vec3{0.35f, 1.2f + 0.1f * std::sin(t * 2.0f), 0.35f});
    if (physics && frame % 90 == 45) physics->hit(s->find("spine_03"), {0, 0, -12});
    PoseContext ctx{s, local, model, world, dt};
    pipe.run(ctx);
  }
};

// ---- scenarios -------------------------------------------------------------------------------
void bench_blend() {
  header("pose blending: SIMD vs scalar (50-bone humanoid)");
  const Skeleton s = rigs::humanoid();
  Rng rng(1);
  std::vector<Transform> a(s.bone_count()), b(s.bone_count()), out(s.bone_count());
  for (std::size_t i = 0; i < a.size(); ++i) {
    a[i] = {from_axis_angle(rng.unit(), rng.uniform(-3, 3)), {rng.uniform(), rng.uniform(), rng.uniform()}, Vec3::one()};
    b[i] = {from_axis_angle(rng.unit(), rng.uniform(-3, 3)), {rng.uniform(), rng.uniform(), rng.uniform()}, Vec3::one()};
  }
  const int n = g_quick ? 2000 : 20000;
  const double simd_ns = median_ns(7, [&] { for (int i = 0; i < n; ++i) anim::blend_poses(a, b, 0.37f, out); }) / n;
  const double scalar_ns = median_ns(7, [&] { for (int i = 0; i < n; ++i) anim::blend_poses_scalar(a, b, 0.37f, out); }) / n;
  std::printf("  simd %8.1f ns/pose   scalar %8.1f ns/pose   speed-up %.2fx\n", simd_ns, scalar_ns, scalar_ns / simd_ns);
  record("blend_simd_ns_per_pose", simd_ns);
  record("blend_scalar_ns_per_pose", scalar_ns);
}

void bench_ik() {
  header("IK accuracy, convergence and cost");
  const Skeleton hs = rigs::humanoid(rigs::BindStyle::BoneAligned);
  std::vector<Transform> local(hs.bone_count()), model(hs.bone_count());
  const BoneIndex a = hs.find("thigh_l"), bb = hs.find("calf_l"), c = hs.find("foot_l");
  local_to_model(hs, hs.bind_local(), model);
  const Vec3 hip = model[static_cast<std::size_t>(a)].translation;
  const float reach = distance(hip, model[static_cast<std::size_t>(bb)].translation) +
                      distance(model[static_cast<std::size_t>(bb)].translation, model[static_cast<std::size_t>(c)].translation);
  const int trials = g_quick ? 2000 : 20000;
  Rng rng(2);
  std::vector<Vec3> targets(static_cast<std::size_t>(trials));
  for (auto& t : targets) t = hip + rng.unit() * rng.uniform(0.15f, 0.97f) * reach;
  double max_err = 0, sum_err = 0;
  const auto t0 = Clock::now();
  for (const Vec3& t : targets) {
    std::copy(hs.bind_local().begin(), hs.bind_local().end(), local.begin());
    local_to_model(hs, local, model);
    const auto r = ik::solve_two_bone(hs, a, bb, c, t, {}, local, model);
    max_err = std::max(max_err, static_cast<double>(r.error));
    sum_err += static_cast<double>(r.error);
  }
  const double two_bone_ns = std::chrono::duration<double, std::nano>(Clock::now() - t0).count() / trials;
  std::printf("  two-bone   mean error %.2e m   max error %.2e m   %7.0f ns/solve (incl. pose reset)\n", sum_err / trials,
              max_err, two_bone_ns);
  record("ik_two_bone_max_error_m", max_err);
  record("ik_two_bone_ns", two_bone_ns);

  const Skeleton cs = rigs::chain(8, 0.25f);
  const auto chain = *ik::Chain::from_names(cs, "root", "bone_8");
  std::vector<Transform> cl(cs.bone_count()), cm(cs.bone_count());
  ik::FabrikSolver fabrik;
  ik::CcdSolver ccd;
  std::vector<ik::JointLimit> limits(chain.size(), ik::JointLimit::cone(Vec3::unit_y(), deg_to_rad(40.0f)));
  struct Row { const char* name; bool use_ccd; bool limited; };
  const Row rows[] = {{"fabrik", false, false}, {"ccd", true, false}, {"fabrik+limits", false, true}, {"ccd+limits", true, true}};
  const int chain_trials = g_quick ? 500 : 5000;
  std::printf("  8-segment chain, %d random reachable targets, tolerance 1 mm:\n", chain_trials);
  std::printf("    %-14s %9s %9s %9s %11s %10s\n", "solver", "converged", "mean it", "max it", "mean err", "ns/solve");
  for (const Row& row : rows) {
    Rng r2(3);
    int converged = 0, max_it = 0;
    double it_sum = 0, err_sum = 0;
    const auto s0 = Clock::now();
    for (int i = 0; i < chain_trials; ++i) {
      const Vec3 target = r2.unit() * r2.uniform(0.3f, 1.9f);
      std::copy(cs.bind_local().begin(), cs.bind_local().end(), cl.begin());
      local_to_model(cs, cl, cm);
      ik::ChainSolveParams p;
      p.max_iterations = row.use_ccd ? 200 : 60;
      if (row.limited) p.limits = limits;
      const auto res = row.use_ccd ? ccd.solve(cs, chain, target, p, cl, cm) : fabrik.solve(cs, chain, target, p, cl, cm);
      converged += res.converged ? 1 : 0;
      it_sum += res.iterations;
      max_it = std::max(max_it, res.iterations);
      err_sum += static_cast<double>(res.error);
    }
    const double ns = std::chrono::duration<double, std::nano>(Clock::now() - s0).count() / chain_trials;
    std::printf("    %-14s %8.1f%% %9.1f %9d %9.2e m %10.0f\n", row.name, 100.0 * converged / chain_trials, it_sum / chain_trials,
                max_it, err_sum / chain_trials, ns);
    const std::string k = std::string("ik_") + row.name;
    record(k + "_converged_pct", 100.0 * converged / chain_trials);
    record(k + "_mean_iterations", it_sum / chain_trials);
    record(k + "_mean_error_m", err_sum / chain_trials);
    record(k + "_ns", ns);
  }

  // Convergence by difficulty: iterations needed as the target nears full extension.
  std::printf("  iterations to 1 mm by target distance (fraction of chain length):\n    %-8s", "dist");
  const float buckets[] = {0.2f, 0.4f, 0.6f, 0.8f, 0.9f, 0.97f};
  for (float d : buckets) std::printf("%8.2f", static_cast<double>(d));
  std::printf("\n");
  for (int use_ccd = 0; use_ccd < 2; ++use_ccd) {
    std::printf("    %-8s", use_ccd ? "ccd" : "fabrik");
    for (float d : buckets) {
      Rng r3(4);
      double it_sum = 0;
      const int n = g_quick ? 100 : 1000;
      for (int i = 0; i < n; ++i) {
        std::copy(cs.bind_local().begin(), cs.bind_local().end(), cl.begin());
        local_to_model(cs, cl, cm);
        ik::ChainSolveParams p;
        p.max_iterations = 300;
        const Vec3 t = r3.unit() * (d * 2.0f);
        it_sum += (use_ccd ? ccd.solve(cs, chain, t, p, cl, cm) : fabrik.solve(cs, chain, t, p, cl, cm)).iterations;
      }
      std::printf("%8.1f", it_sum / n);
      char key[64];
      std::snprintf(key, sizeof(key), "ik_%s_iterations_at_%.2f", use_ccd ? "ccd" : "fabrik", static_cast<double>(d));
      record(key, it_sum / n);
    }
    std::printf("\n");
  }
}

void bench_character(const Skeleton& s, const anim::AnimationClip* clips, const proc::HeightfieldGround& ground) {
  header("full character frame: cost per stage (humanoid, all systems on)");
  Character c(s, &clips[0], &clips[1], &clips[2], &ground, true, 0.0f);
  const float dt = 1.0f / 60.0f;
  for (int i = 0; i < 120; ++i) c.step(dt, ground);
  // Time each stage separately by replaying the frame's steps.
  struct Stage { const char* name; PoseModifier* m; };
  std::vector<Stage> stages = {{"lean", c.lean.get()},       {"balance", c.balance.get()}, {"foot_placement", c.feet.get()},
                               {"ik_rig", &c.ikrig},          {"aim", c.aim.get()},         {"physics", c.physics.get()}};
  const int frames = g_quick ? 300 : 3000;
  std::vector<double> stage_ns(stages.size(), 0.0);
  double anim_ns = 0, fk_ns = 0;
  for (auto& st : stages) st.m->enabled = false;  // drive them by hand below
  for (int f = 0; f < frames; ++f) {
    const float t = static_cast<float>(f) * dt;
    c.controller.update({std::sin(t) * 2.0f, 0, 2.0f}, 0.2f, dt);
    c.sm.params().set("speed", length(c.controller.velocity));
    c.blend->set_parameter(length(c.controller.velocity));
    auto a0 = Clock::now();
    c.layers->advance(dt);
    c.layers->evaluate(c.local);
    auto a1 = Clock::now();
    local_to_model(s, c.local, c.model);
    auto a2 = Clock::now();
    anim_ns += std::chrono::duration<double, std::nano>(a1 - a0).count();
    fk_ns += std::chrono::duration<double, std::nano>(a2 - a1).count();
    c.world = c.controller.root();
    c.world.translation.y = ground.height(c.world.translation.x, c.world.translation.z);
    c.lean->acceleration = c.controller.acceleration;
    c.aim->target = c.world.translation + Vec3{2, 1.6f, 5};
    c.ikrig.goal(0).target = transform_point(c.world, Vec3{0.35f, 1.2f, 0.35f});
    PoseContext ctx{&s, c.local, c.model, c.world, dt};
    for (std::size_t k = 0; k < stages.size(); ++k) {
      const auto s0 = Clock::now();
      stages[k].m->apply(ctx);
      stage_ns[k] += std::chrono::duration<double, std::nano>(Clock::now() - s0).count();
    }
  }
  double total = anim_ns + fk_ns;
  std::printf("  %-22s %8.2f us\n", "animation (sm+layers)", anim_ns / frames / 1000.0);
  std::printf("  %-22s %8.2f us\n", "local->model", fk_ns / frames / 1000.0);
  record("frame_anim_us", anim_ns / frames / 1000.0);
  record("frame_fk_us", fk_ns / frames / 1000.0);
  for (std::size_t k = 0; k < stages.size(); ++k) {
    std::printf("  %-22s %8.2f us\n", stages[k].name, stage_ns[k] / frames / 1000.0);
    record(std::string("frame_") + stages[k].name + "_us", stage_ns[k] / frames / 1000.0);
    total += stage_ns[k];
  }
  std::printf("  %-22s %8.2f us  (%.2f%% of a 60 Hz frame)\n", "total", total / frames / 1000.0, total / frames / 1e9 * 60.0 * 100.0);
  record("frame_total_us", total / frames / 1000.0);
}

void bench_crowd(const Skeleton& s, const anim::AnimationClip* clips, const proc::HeightfieldGround& ground) {
  header("crowd scaling: N characters, serial vs JobSystem (no physics)");
  JobSystem jobs;
  std::printf("  worker threads: %u (+ caller)\n", jobs.worker_count());
  record("crowd_worker_threads", jobs.worker_count());
  const int counts[] = {1, 16, 64, 256, 1024};
  std::printf("  %6s %12s %12s %9s %12s\n", "N", "serial ms", "parallel ms", "speed-up", "identical");
  for (int n : counts) {
    if (g_quick && n > 256) break;
    auto make = [&] {
      std::vector<std::unique_ptr<Character>> v;
      for (int i = 0; i < n; ++i) v.push_back(std::make_unique<Character>(s, &clips[0], &clips[1], &clips[2], &ground, false, static_cast<float>(i) * 0.37f));
      return v;
    };
    auto serial = make(), parallel = make();
    const float dt = 1.0f / 60.0f;
    const int frames = g_quick ? 20 : 60;
    double ser = 0, par = 0;
    for (int f = 0; f < frames; ++f) {
      auto a = Clock::now();
      for (auto& c : serial) c->step(dt, ground);
      auto b = Clock::now();
      jobs.parallel_for(parallel.size(), 4, [&](std::size_t lo, std::size_t hi) {
        for (std::size_t i = lo; i < hi; ++i) parallel[i]->step(dt, ground);
      });
      auto c2 = Clock::now();
      ser += std::chrono::duration<double, std::milli>(b - a).count();
      par += std::chrono::duration<double, std::milli>(c2 - b).count();
    }
    bool same = true;
    for (int i = 0; i < n; ++i) {
      same = same && std::memcmp(serial[static_cast<std::size_t>(i)]->local.data(), parallel[static_cast<std::size_t>(i)]->local.data(),
                                 s.bone_count() * sizeof(Transform)) == 0;
    }
    std::printf("  %6d %12.3f %12.3f %8.2fx %12s\n", n, ser / frames, par / frames, ser / par, same ? "yes" : "NO");
    record("crowd_" + std::to_string(n) + "_serial_ms", ser / frames);
    record("crowd_" + std::to_string(n) + "_parallel_ms", par / frames);
    record("crowd_" + std::to_string(n) + "_identical", same ? 1 : 0);
  }
}

void bench_memory(const Skeleton& s, const anim::AnimationClip* clips, const proc::HeightfieldGround& ground) {
  header("memory");
  const long long b0 = g_alloc_bytes.load(), c0 = g_alloc_count.load();
  auto ch = std::make_unique<Character>(s, &clips[0], &clips[1], &clips[2], &ground, true, 0.0f);
  for (int i = 0; i < 120; ++i) ch->step(1.0f / 60.0f, ground);  // include warm-up growth
  const long long bytes = g_alloc_bytes.load() - b0, count = g_alloc_count.load() - c0;
  const long long f0 = g_alloc_count.load();
  for (int i = 0; i < 600; ++i) ch->step(1.0f / 60.0f, ground);
  const long long steady = g_alloc_count.load() - f0;
  std::size_t clip_bytes = 0;
  for (int i = 0; i < 3; ++i) clip_bytes += clips[i].memory_bytes();
  std::printf("  character instance (all systems, after warm-up): %.1f KiB in %lld allocations\n", static_cast<double>(bytes) / 1024.0, count);
  std::printf("  heap allocations during 600 steady-state frames: %lld\n", steady);
  std::printf("  pose buffer: %zu bytes per pose (%zu bones x %zu B)\n", s.bone_count() * sizeof(Transform), s.bone_count(), sizeof(Transform));
  std::printf("  3 locomotion clips (shared): %.1f KiB\n", static_cast<double>(clip_bytes) / 1024.0);
  record("memory_character_kib", static_cast<double>(bytes) / 1024.0);
  record("memory_steady_state_allocations", static_cast<double>(steady));
  record("memory_clips_kib", static_cast<double>(clip_bytes) / 1024.0);
}

void bench_stability(const Skeleton& s, const anim::AnimationClip* clips, const proc::HeightfieldGround& ground, bool physics) {
  header(physics ? "stability: long run, every system on, periodic hits" : "stability: long run, no physics");
  Character c(s, &clips[0], &clips[1], &clips[2], &ground, physics, 0.5f);
  const int frames = g_quick ? 2000 : 20000;
  std::vector<Transform> prev(s.bone_count());
  float worst_rot = 0, worst_pos = 0;
  int invalid = 0, worst_frame = 0;
  std::size_t worst_bone = 0;
  const float dt = 1.0f / 60.0f;
  for (int f = 0; f < frames; ++f) {
    prev = c.local;
    c.step(dt, ground);
    if (!validate_pose(s, c.local).is_ok()) ++invalid;
    if (f < 10) continue;
    for (std::size_t i = 0; i < c.local.size(); ++i) {
      const float w = angle(conjugate(prev[i].rotation) * c.local[i].rotation) / dt;
      if (w > worst_rot) {
        worst_rot = w;
        worst_bone = i;
        worst_frame = f;
      }
    }
    worst_pos = std::max(worst_pos, distance(prev[static_cast<std::size_t>(s.find("pelvis"))].translation,
                                             c.local[static_cast<std::size_t>(s.find("pelvis"))].translation) / dt);
  }
  std::printf("  %d frames: invalid poses %d, pipeline faults %d, max pelvis speed %.2f m/s\n", frames, invalid,
              c.pipe.fault_count(), static_cast<double>(worst_pos));
  std::printf("  max local angular speed %.1f rad/s (%s, frame %d)\n", static_cast<double>(worst_rot),
              s.name(static_cast<BoneIndex>(worst_bone)).c_str(), worst_frame);
  const std::string k = physics ? "stability_" : "stability_nophys_";
  record(k + "invalid_poses", invalid);
  record(k + "pipeline_faults", c.pipe.fault_count());
  record(k + "max_angular_speed", static_cast<double>(worst_rot));
}

void bench_motion(const Skeleton& s, const anim::AnimationClip* clips) {
  header("motion matching search: SIMD vs scalar by database size");
  std::printf("  %9s %12s %12s %9s\n", "frames", "simd us", "scalar us", "speed-up");
  for (int copies : {1, 10, 100, 400}) {
    if (g_quick && copies > 100) break;
    std::vector<mm::ClipEntry> entries;
    for (int k = 0; k < copies; ++k) {
      const float v = 0.5f + 3.0f * static_cast<float>(k) / static_cast<float>(copies);
      entries.push_back({&clips[0], {}, 0.0f});
      entries.push_back({&clips[1], {0, 0, v}, 0.0f});
      entries.push_back({&clips[2], {0, 0, v * 1.5f}, 0.3f});
    }
    mm::MotionDatabase db;
    mm::FeatureSettings fs;
    fs.left_foot = s.find("foot_l");
    fs.right_foot = s.find("foot_r");
    fs.hips = s.find("pelvis");
    (void)db.build(s, entries, fs);
    std::vector<float> q(db.features(db.frame_count() / 3).begin(), db.features(db.frame_count() / 3).end());
    for (float& x : q) x += 0.3f;
    std::size_t sink = 0;
    const int reps = g_quick ? 20 : 100;
    const double simd = median_ns(9, [&] { for (int i = 0; i < reps; ++i) sink += db.search(q).frame; }) / reps / 1000.0;
    const double scalar = median_ns(9, [&] { for (int i = 0; i < reps; ++i) sink += db.search_scalar(q).frame; }) / reps / 1000.0;
    std::printf("  %9zu %12.2f %12.2f %8.2fx%s\n", db.frame_count(), simd, scalar, scalar / simd, sink == 1 ? " " : "");
    record("mm_" + std::to_string(db.frame_count()) + "_simd_us", simd);
    record("mm_" + std::to_string(db.frame_count()) + "_scalar_us", scalar);
  }
}

}  // namespace

int main(int argc, char** argv) {
  const char* json_path = nullptr;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--quick") == 0) g_quick = true;
    if (std::strcmp(argv[i], "--json") == 0 && i + 1 < argc) json_path = argv[++i];
  }
  std::printf("FluidDynamics benchmarks%s (simd: %s)\n", g_quick ? " [quick]" : "", simd::kEnabled ? "SSE2" : "scalar fallback");
  const Skeleton s = rigs::humanoid(rigs::BindStyle::BoneAligned);
  const anim::AnimationClip clips[3] = {rigs::idle_clip(s), rigs::locomotion_clip(s, rigs::walk_params()),
                                        rigs::locomotion_clip(s, rigs::run_params())};
  const auto ground = proc::HeightfieldGround::bumps(0.06f, 2.0f, 11);
  bench_blend();
  bench_ik();
  bench_character(s, clips, ground);
  bench_crowd(s, clips, ground);
  bench_memory(s, clips, ground);
  bench_stability(s, clips, ground, false);
  bench_stability(s, clips, ground, true);
  bench_motion(s, clips);
  if (json_path != nullptr) {
    std::ofstream f(json_path);
    f << "{\n" << g_json << "\n}\n";
    std::printf(f ? "\nwrote %s\n" : "\ncould not write %s\n", json_path);
  }
  return 0;
}
