// IK playground: one skeleton with three independent chains (an analytic two-bone limb and two
// 8-segment chains for FABRIK and CCD), all driven by one IKRig so they share the pipeline.
#include <imgui.h>

#include <cmath>
#include <cstdio>
#include <string>

#include "fd/ik/ik_rig.hpp"
#include "scenes.hpp"

namespace demo {

namespace {

using fd::BoneIndex;
using fd::Transform;
using fd::Vec3;
namespace ik = fd::ik;

constexpr int kSegments = 8;
constexpr float kSegmentLength = 0.18f;
constexpr float kBaseHeight = 0.25f;
constexpr float kBaseX[3] = {-1.9f, 0.0f, 1.9f};
constexpr const char* kTitles[3] = {"Two-bone (analytic)", "FABRIK, 8 segments", "CCD, 8 segments"};
constexpr Color kChainColors[3] = {{0.9f, 0.66f, 0.45f}, {0.55f, 0.8f, 0.55f}, {0.55f, 0.66f, 0.92f}};

fd::Skeleton build_skeleton() {
  fd::SkeletonBuilder b;
  b.add_bone("root", "", Transform::identity());
  b.add_bone("tb_upper", "root", Transform::from_translation({kBaseX[0], kBaseHeight, 0.0f}));
  b.add_bone("tb_lower", "tb_upper", Transform::from_translation({0.0f, 0.7f, 0.0f}));
  b.add_bone("tb_end", "tb_lower", Transform::from_translation({0.0f, 0.6f, 0.0f}));
  for (int c = 1; c < 3; ++c) {
    const std::string prefix = c == 1 ? "fab_" : "ccd_";
    b.add_bone(prefix + "0", "root", Transform::from_translation({kBaseX[c], kBaseHeight, 0.0f}));
    for (int i = 1; i <= kSegments; ++i) {
      b.add_bone(prefix + std::to_string(i), prefix + std::to_string(i - 1),
                 Transform::from_translation({0.0f, kSegmentLength, 0.0f}));
    }
  }
  auto r = b.build();
  check(r.status(), "IK playground skeleton");
  return r ? std::move(r).value() : fd::Skeleton{};
}

class IkScene final : public Scene {
 public:
  IkScene();
  void step(float dt, const FrameInput& input) override;
  void draw(const Toggles& t, const View& view) override;
  void ui() override;
  Vec3 focus() const override { return {0.0f, 1.0f, 0.0f}; }
  void default_camera(OrbitCamera& cam) const override {
    cam.yaw = 0.15f;
    cam.pitch = 0.2f;
    cam.distance = 6.5f;
  }
  std::vector<SkeletonView> skeletons() const override { return {{&s_, model_, Transform::identity()}}; }
  fd::ModifierPipeline* pipeline() override { return &pipe_; }
  std::vector<fd::PoseModifier*> modifiers() override { return {&rig_}; }
  std::string stats() const override {
    std::string out;
    for (int c = 0; c < 3; ++c) {
      const ik::SolveResult& r = rig_.goal(goal_[c]).last_result;
      char text[96];
      std::snprintf(text, sizeof text, "%s%s: %.2f mm / %d it", c ? ", " : "", kTitles[c], dbl(r.error * 1000.0f),
                    r.iterations);
      out += text;
    }
    return out;
  }
  bool set_option(std::string_view key, std::string_view value) override {
    if (key == "limits") {
      limits_ = value != "0";
      apply_limits();
      return true;
    }
    if (key == "reset") {
      reset_each_frame_ = value != "0";
      return true;
    }
    return false;
  }

 private:
  void apply_limits();

  fd::Skeleton s_;
  ik::IKRig rig_;
  fd::ModifierPipeline pipe_;
  std::vector<Transform> local_, model_;
  int goal_[3] = {0, 0, 0};
  Vec3 target_[3];
  Vec3 manual_[3];
  Vec3 pole_[3];
  bool use_pole_[3] = {true, true, false};
  bool animate_ = true, reset_each_frame_ = true, limits_ = false;
  float swing_limit_deg_ = 35.0f;
  float time_ = 0.0f;
  GroundMesh ground_;
};

IkScene::IkScene() : s_(build_skeleton()), local_(s_.bind_local().begin(), s_.bind_local().end()), model_(s_.bone_count()) {
  fd::local_to_model(s_, local_, model_);
  const char* roots[3] = {"tb_upper", "fab_0", "ccd_0"};
  const char* tips[3] = {"tb_end", "fab_8", "ccd_8"};
  const ik::SolverType solvers[3] = {ik::SolverType::TwoBone, ik::SolverType::Fabrik, ik::SolverType::Ccd};
  for (int c = 0; c < 3; ++c) {
    ik::Goal g;
    g.name = kTitles[c];
    g.solver = solvers[c];
    if (auto chain = ik::Chain::from_names(s_, roots[c], tips[c])) g.chain = chain.value();
    g.space = ik::Space::Model;
    g.max_iterations = 30;
    g.tolerance = 1e-3f;
    g.max_step_angle = fd::deg_to_rad(20.0f);
    manual_[c] = {kBaseX[c] + 0.4f, 1.1f, 0.4f};
    pole_[c] = {kBaseX[c] - 0.75f, 0.9f, 0.5f};
    target_[c] = manual_[c];
    g.target = target_[c];
    if (auto added = rig_.add_goal(s_, g)) {
      goal_[c] = added.value();
    } else {
      check(added.status(), "IK goal");
    }
  }
  pipe_.add(&rig_);
  ground_.build([](float, float) { return 0.0f; }, -8.0f, -8.0f, 8.0f, 8.0f, 0.5f);
}

void IkScene::apply_limits() {
  for (int c = 1; c < 3; ++c) {
    ik::Goal& g = rig_.goal(goal_[c]);
    g.limits.clear();
    if (limits_) g.limits.assign(g.chain.size(), ik::JointLimit::cone(Vec3::unit_y(), fd::deg_to_rad(swing_limit_deg_)));
  }
}

void IkScene::step(float dt, const FrameInput&) {
  time_ += dt;
  for (int c = 0; c < 3; ++c) {
    if (animate_) {
      const float t = time_ + 1.7f * static_cast<float>(c);
      target_[c] = Vec3{kBaseX[c], kBaseHeight, 0.0f} +
                   Vec3{0.5f * std::sin(0.7f * t), 0.8f + 0.3f * std::sin(1.15f * t + 0.5f), 0.45f * std::cos(0.8f * t)};
    } else {
      target_[c] = manual_[c];
    }
    ik::Goal& g = rig_.goal(goal_[c]);
    g.target = target_[c];
    g.pole = use_pole_[c] ? std::optional<Vec3>(pole_[c]) : std::nullopt;
  }
  if (reset_each_frame_) local_.assign(s_.bind_local().begin(), s_.bind_local().end());
  fd::local_to_model(s_, local_, model_);
  timings.anim_ms = 0.0;

  const auto t0 = Clock::now();
  fd::PoseContext ctx{&s_, local_, model_, Transform::identity(), dt};
  pipe_.run(ctx);
  timings.pipeline_ms = ms_since(t0);
  timings.attach_ms = 0.0;
}

void IkScene::draw(const Toggles& t, const View& view) {
  ground_.draw();
  const auto pos = [&](BoneIndex b) { return model_[static_cast<std::size_t>(b)].translation; };
  for (int c = 0; c < 3; ++c) {
    const ik::Goal& g = rig_.goal(goal_[c]);
    const Vec3 base{kBaseX[c], kBaseHeight, 0.0f};
    gfx::box(Transform::from_translation({base.x, base.y * 0.5f, base.z}), {0.16f, kBaseHeight * 0.5f, 0.16f},
             {0.4f, 0.41f, 0.45f});
    if (!t.mannequin) continue;
    const std::size_t n = g.chain.size();
    for (std::size_t i = 0; i + 1 < n; ++i) {
      const float taper = 1.0f - 0.45f * static_cast<float>(i) / static_cast<float>(n);
      const float r = (c == 0 ? 0.06f : 0.04f) * taper;
      gfx::capsule(pos(g.chain.bones[i]), pos(g.chain.bones[i + 1]), r, kChainColors[c]);
      gfx::sphere(pos(g.chain.bones[i]), r * 1.25f, mix(kChainColors[c], {0.2f, 0.2f, 0.22f}, 0.45f));
    }
    gfx::sphere(pos(g.chain.tip()), 0.035f, {0.95f, 0.95f, 0.95f});
  }

  gfx::begin_overlay();
  for (int c = 0; c < 3; ++c) {
    const ik::Goal& g = rig_.goal(goal_[c]);
    const Vec3 tip = pos(g.chain.tip());
    if (t.ik_targets) {
      gfx::dot(g.target, 0.04f, palette::kTarget);
      gfx::cross(g.target, 0.09f, palette::kTarget, 2.0f);
      if (g.last_result.error > 5e-4f) gfx::line(tip, g.target, palette::kTarget, 1.5f);
      if (g.pole) {
        const Vec3 mid = pos(g.chain.bones[g.chain.size() / 2]);
        gfx::line(mid, *g.pole, palette::kPole, 1.5f);
        gfx::dot(*g.pole, 0.03f, palette::kPole);
      }
    }
    char text[96];
    std::snprintf(text, sizeof text, "%.1f mm, %d it%s%s", dbl(g.last_result.error * 1000.0f), g.last_result.iterations,
                  g.last_result.converged ? ", converged" : "", g.last_result.reachable ? "" : ", out of reach");
    view.label({kBaseX[c], 2.12f, 0.0f}, kTitles[c], kChainColors[c]);
    view.label({kBaseX[c], 1.98f, 0.0f}, text, {0.92f, 0.92f, 0.92f});
  }
  gfx::end_overlay();
}

void IkScene::ui() {
  ImGui::Checkbox("Animate targets", &animate_);
  ImGui::Checkbox("Reset to bind pose every frame", &reset_each_frame_);
  ImGui::TextDisabled("Off: each solve warm-starts from the last result");
  for (int c = 0; c < 3; ++c) {
    ik::Goal& g = rig_.goal(goal_[c]);
    ImGui::PushID(c);
    ImGui::SeparatorText(kTitles[c]);
    ImGui::Checkbox("Enabled", &g.enabled);
    if (c < 2) {
      ImGui::SameLine();
      ImGui::Checkbox("Pole", &use_pole_[c]);
    }
    if (!animate_) ImGui::DragFloat3("Target", &manual_[c].x, 0.01f);
    if (use_pole_[c]) ImGui::DragFloat3("Pole", &pole_[c].x, 0.01f);
    ImGui::SliderFloat("Weight", &g.weight, 0.0f, 1.0f);
    if (c == 0) {
      ImGui::SliderFloat("Softness", &g.softness, 0.0f, 0.2f);
    } else {
      ImGui::SliderInt("Max iterations", &g.max_iterations, 1, 60);
    }
    if (c == 2) {
      float step_deg = fd::rad_to_deg(g.max_step_angle);
      if (ImGui::SliderFloat("Max step", &step_deg, 1.0f, 180.0f, "%.0f deg")) g.max_step_angle = fd::deg_to_rad(step_deg);
    }
    const ik::SolveResult& r = g.last_result;
    ImGui::Text("error %.2f mm   iterations %d", dbl(r.error * 1000.0f), r.iterations);
    ImGui::TextColored(r.converged ? ImVec4(0.4f, 1.0f, 0.5f, 1.0f) : ImVec4(1.0f, 0.6f, 0.3f, 1.0f), "%s%s",
                       r.converged ? "converged" : "not converged", r.reachable ? "" : " (target out of reach)");
    ImGui::PopID();
  }
  ImGui::SeparatorText("Joint limits (FABRIK + CCD)");
  bool changed = ImGui::Checkbox("Cone limits on every joint", &limits_);
  changed |= ImGui::SliderFloat("Swing limit", &swing_limit_deg_, 5.0f, 90.0f, "%.0f deg");
  if (changed) apply_limits();
}

}  // namespace

std::unique_ptr<Scene> make_ik_scene() { return std::make_unique<IkScene>(); }

}  // namespace demo
