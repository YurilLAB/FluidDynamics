// Physics: PhysicalAnimation on an idling humanoid. Hits raise physics weights around the struck
// bone and fall back over the recovery time; "go limp" hands the whole body to the ragdoll; a
// partial ragdoll keeps the arms loose through base weights.
#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "fd/anim/sources.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd/physics/physical_animation.hpp"
#include "fd/procedural/balance.hpp"
#include "scenes.hpp"

namespace demo {

namespace {

using fd::BoneIndex;
using fd::Transform;
using fd::Vec3;
namespace anim = fd::anim;

constexpr const char* kReadoutBones[] = {"pelvis",     "spine_01",   "spine_02", "spine_03",   "neck",
                                         "head",       "upperarm_l", "lowerarm_l", "hand_l",   "upperarm_r",
                                         "lowerarm_r", "hand_r",     "thigh_l",  "calf_l",     "thigh_r",
                                         "calf_r"};

fd::BoneMask simulated_mask(const fd::Skeleton& s) {
  fd::BoneMask m = fd::BoneMask::uniform(s, 1.0f);
  for (BoneIndex b = 0; b < static_cast<BoneIndex>(s.bone_count()); ++b) {
    const std::string& n = s.name(b);
    const bool finger = n.find("thumb") != std::string::npos || n.find("index") != std::string::npos ||
                        n.find("middle") != std::string::npos;
    if (n == "root" || n == "head_end" || finger) m.set(b, 0.0f);
  }
  return m;
}

class PhysicsScene final : public Scene {
 public:
  PhysicsScene();
  void step(float dt, const FrameInput& input) override;
  void draw(const Toggles& t, const View& view) override;
  void ui() override;
  Vec3 focus() const override { return {0.0f, 0.9f, 0.0f}; }
  void default_camera(OrbitCamera& cam) const override {
    cam.yaw = 0.75f;
    cam.pitch = 0.2f;
    cam.distance = 4.0f;
  }
  std::vector<SkeletonView> skeletons() const override { return {{&s_, model_, world_}}; }
  fd::ModifierPipeline* pipeline() override { return &pipe_; }
  std::vector<fd::PoseModifier*> modifiers() override { return {&phys_}; }
  anim::LayerStack* layers() override { return &layers_; }
  std::vector<std::string> layer_names() const override { return {"base: idle"}; }
  void scripted_event() override;
  bool set_option(std::string_view key, std::string_view value) override;
  std::string stats() const override {
    char text[160];
    std::snprintf(text, sizeof text, "worst constraint error %.2f mm, spine_03 weight %.2f, pipeline faults %d",
                  dbl(worst_constraint_ * 1000.0f), dbl(phys_.physics_weight(bone("spine_03"))), pipe_.fault_count());
    return text;
  }

 private:
  BoneIndex bone(const char* name) const { return s_.find(name); }
  void hit(const char* bone_name, Vec3 direction, float scale, int spread, float recovery);
  void hit_chest() { hit("spine_03", {0.0f, 0.05f, -1.0f}, 1.0f, 3, 1.0f); }
  void hit_head() { hit("head", {-0.5f, 0.1f, -0.85f}, 0.4f, 2, 0.9f); }
  void push_left_arm() { hit("hand_l", {0.2f, 0.45f, 1.0f}, 0.3f, 1, 1.2f); }
  void update_base_weights();
  void update_colliders();

  fd::Skeleton s_;
  anim::AnimationClip idle_;
  anim::ClipPlayer idle_player_;
  anim::LayerStack layers_;
  fd::proc::PlaneGround ground_query_;
  fd::phys::PhysicalAnimation phys_;
  fd::ModifierPipeline pipe_;
  std::vector<Transform> local_, model_;
  Transform world_;
  std::vector<float> heat_;
  std::vector<float> masses_;
  Mannequin body_;
  GroundMesh ground_;

  bool loose_arms_ = false, sphere_on_ = true;
  float arm_weight_ = 0.7f, impulse_ = 22.0f;
  std::string scripted_ = "chest";
  BoneIndex hit_bone_ = fd::kInvalidBone;
  Vec3 hit_dir_;
  float hit_age_ = 1e9f;
  float worst_constraint_ = 0.0f;
};

PhysicsScene::PhysicsScene()
    : s_(fd::rigs::humanoid(fd::rigs::BindStyle::BoneAligned)),
      idle_(fd::rigs::idle_clip(s_)),
      idle_player_(&idle_),
      layers_(s_),
      phys_(s_, simulated_mask(s_), fd::proc::default_masses(s_)),
      local_(s_.bone_count()),
      model_(s_.bone_count()),
      heat_(s_.bone_count(), 0.0f),
      masses_(fd::proc::default_masses(s_)),
      body_(s_) {
  layers_.add_layer({"base", &idle_player_, anim::LayerMode::Override, {}, 1.0f, {}});
  phys_.ground = &ground_query_;
  pipe_.add(&phys_);
  update_colliders();
  ground_.build([](float, float) { return 0.0f; }, -8.0f, -8.0f, 8.0f, 8.0f, 0.5f);
}

void PhysicsScene::hit(const char* bone_name, Vec3 direction, float scale, int spread, float recovery) {
  hit_bone_ = bone(bone_name);
  hit_dir_ = fd::normalize(direction);
  hit_age_ = 0.0f;
  phys_.hit(hit_bone_, hit_dir_ * (impulse_ * scale), 1.0f, spread, recovery);
}

void PhysicsScene::update_base_weights() {
  if (!loose_arms_) {
    // Note: an empty BoneMask means weight 1 everywhere, so "no base weight" is uniform(0).
    phys_.set_base_weights(fd::BoneMask::uniform(s_, 0.0f));
    return;
  }
  phys_.set_base_weights(fd::BoneMask::combine_max(fd::BoneMask::subtree(s_, bone("upperarm_l"), arm_weight_),
                                                   fd::BoneMask::subtree(s_, bone("upperarm_r"), arm_weight_)));
}

void PhysicsScene::update_colliders() {
  phys_.spheres.clear();
  if (sphere_on_) phys_.spheres.push_back({{0.05f, 0.3f, -0.62f}, 0.3f});
}

void PhysicsScene::scripted_event() {
  if (scripted_ == "head") {
    hit_head();
  } else if (scripted_ == "arm") {
    push_left_arm();
  } else if (scripted_ == "limp") {
    phys_.go_limp(true);
  } else {
    hit_chest();
  }
}

bool PhysicsScene::set_option(std::string_view key, std::string_view value) {
  if (key == "event") {
    scripted_ = std::string(value);
    return true;
  }
  if (key == "loose_arms") {
    loose_arms_ = value != "0";
    update_base_weights();
    return true;
  }
  if (key == "impulse") {
    impulse_ = std::stof(std::string(value));
    return true;
  }
  return false;
}

void PhysicsScene::step(float dt, const FrameInput&) {
  auto t0 = Clock::now();
  layers_.advance(dt);
  layers_.evaluate(local_);
  fd::local_to_model(s_, local_, model_);
  timings.anim_ms = ms_since(t0);

  t0 = Clock::now();
  fd::PoseContext ctx{&s_, local_, model_, world_, dt};
  pipe_.run(ctx);
  timings.pipeline_ms = ms_since(t0);
  timings.attach_ms = 0.0;

  for (std::size_t b = 0; b < heat_.size(); ++b) heat_[b] = phys_.physics_weight(static_cast<BoneIndex>(b));
  hit_age_ += dt;
  worst_constraint_ = std::max(worst_constraint_, phys_.ragdoll.constraint_error());
}

void PhysicsScene::draw(const Toggles& t, const View& view) {
  ground_.draw();
  for (const auto& sphere : phys_.spheres) gfx::sphere(sphere.center, sphere.radius, {0.36f, 0.52f, 0.56f});
  if (t.mannequin) body_.draw(model_, world_, heat_);

  gfx::begin_overlay();
  if (t.ragdoll) {
    const auto particles = phys_.ragdoll.particles();
    for (const auto& p : particles) {
      if (p.parent >= 0) gfx::line(particles[static_cast<std::size_t>(p.parent)].x, p.x, palette::kPole, 2.0f);
    }
    for (const auto& p : particles) {
      gfx::dot(p.x, 0.022f, mix({0.3f, 0.55f, 1.0f}, palette::kTarget, p.weight));
    }
  }
  if (t.balance) {
    // Centre of mass over the planted feet (no balance controller here: shows why a limp body falls).
    const Vec3 com = fd::transform_point(world_, fd::proc::center_of_mass(s_, model_, masses_));
    std::vector<fd::proc::Vec2> feet;
    for (const char* n : {"foot_l", "ball_l", "toe_l", "foot_r", "ball_r", "toe_r"}) {
      const Vec3 p = fd::transform_point(world_, model_[static_cast<std::size_t>(bone(n))].translation);
      if (p.y < 0.15f) feet.push_back({p.x, p.z});
    }
    const auto hull = fd::proc::convex_hull(feet);
    std::vector<Vec3> poly;
    for (const auto& p : hull) poly.push_back({p.x, 0.012f, p.z});
    gfx::polyline(poly, palette::kSupport, true, 2.5f);
    gfx::line(com, {com.x, 0.0f, com.z}, palette::kCom, 1.5f);
    gfx::cross({com.x, 0.012f, com.z}, 0.05f, palette::kCom, 2.5f);
    gfx::dot(com, 0.035f, palette::kCom);
  }
  if (hit_bone_ != fd::kInvalidBone && hit_age_ < 0.8f) {
    const Vec3 at = fd::transform_point(world_, model_[static_cast<std::size_t>(hit_bone_)].translation);
    const float a = 1.0f - hit_age_ / 0.8f;
    gfx::arrow(at - hit_dir_ * 0.6f, at - hit_dir_ * 0.08f, {1.0f, 0.85f, 0.2f, a}, 4.0f);
    view.label(at - hit_dir_ * 0.7f, "impulse", {1.0f, 0.85f, 0.2f, a});
  }
  gfx::end_overlay();
}

void PhysicsScene::ui() {
  ImGui::SliderFloat("Impulse", &impulse_, 2.0f, 60.0f, "%.0f kg m/s");
  if (ImGui::Button("Hit chest")) hit_chest();
  ImGui::SameLine();
  if (ImGui::Button("Hit head")) hit_head();
  ImGui::SameLine();
  if (ImGui::Button("Push left arm")) push_left_arm();
  if (ImGui::Button(phys_.limp() ? "Recover" : "Go limp")) phys_.go_limp(!phys_.limp());
  ImGui::SameLine();
  if (ImGui::Button("Snap to animation")) {
    phys_.go_limp(false);
    phys_.ragdoll.snap_to_targets();
  }
  bool changed = ImGui::Checkbox("Partial ragdoll: loose arms", &loose_arms_);
  changed |= ImGui::SliderFloat("Arm base weight", &arm_weight_, 0.0f, 1.0f);
  if (changed) update_base_weights();
  if (ImGui::Checkbox("Sphere collider", &sphere_on_)) update_colliders();
  ImGui::SliderFloat("Weight halflife", &phys_.weight_halflife, 0.01f, 0.5f, "%.2f s");

  ImGui::SeparatorText("Ragdoll");
  ImGui::Text("%d particles, constraint error %.2f mm", static_cast<int>(phys_.ragdoll.particles().size()),
              dbl(phys_.ragdoll.constraint_error() * 1000.0f));
  ImGui::Text("Kinetic energy %.2f J%s", dbl(phys_.ragdoll.kinetic_energy()), phys_.limp() ? "   (limp)" : "");

  ImGui::SeparatorText("Physics weights");
  for (const char* n : kReadoutBones) {
    const float w = phys_.physics_weight(bone(n));
    char overlay[48];
    std::snprintf(overlay, sizeof overlay, "%s %.2f", n, dbl(w));
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImVec4(0.35f + 0.6f * w, 0.55f - 0.25f * w, 0.95f - 0.7f * w, 1.0f));
    ImGui::ProgressBar(w, ImVec2(-1.0f, 0.0f), overlay);
    ImGui::PopStyleColor();
  }
}

}  // namespace

std::unique_ptr<Scene> make_physics_scene() { return std::make_unique<PhysicsScene>(); }

}  // namespace demo
