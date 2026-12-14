// Creature: a quadruped trotting over bumpy ground. Each leg is a FABRIK goal (upper leg to paw)
// whose target is a foot planted on a ground ray hit; diagonal leg pairs step in turn when the
// body has moved too far from their planted feet. The body follows the ground's height, pitch
// and roll under the hips through springs.
#include <imgui.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include "fd/anim/sources.hpp"
#include "fd/ik/ik_rig.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd/procedural/balance.hpp"
#include "fd/procedural/spring.hpp"
#include "scenes.hpp"

namespace demo {

namespace {

using fd::BoneIndex;
using fd::Quat;
using fd::Transform;
using fd::Vec3;
namespace anim = fd::anim;
namespace ik = fd::ik;
namespace proc = fd::proc;

/// Bind pose plus a wagging tail and a slight head bob.
void creature_idle(const fd::Skeleton& s, float t, std::span<Transform> out) {
  const auto bind = s.bind_local();
  std::copy(bind.begin(), bind.end(), out.begin());
  const char* tail[] = {"tail_01", "tail_02", "tail_03"};
  for (int k = 0; k < 3; ++k) {
    const BoneIndex b = s.find(tail[k]);
    const float swing = 0.35f * std::sin(3.0f * t - 0.8f * static_cast<float>(k));
    out[static_cast<std::size_t>(b)].rotation =
        fd::normalize(fd::rigs::bind_relative_rotation(s, b, fd::from_axis_angle(Vec3::unit_y(), swing)));
  }
  const BoneIndex neck = s.find("neck");
  out[static_cast<std::size_t>(neck)].rotation = fd::normalize(
      fd::rigs::bind_relative_rotation(s, neck, fd::from_axis_angle(Vec3::unit_x(), 0.06f * std::sin(2.0f * t))));
}

struct Leg {
  Leg(const char* upper_bone, const char* paw_bone, int pair) : upper(upper_bone), paw(paw_bone), group(pair) {}
  const char* upper;
  const char* paw;
  int group;           // diagonal pair: 0 = front-left + hind-right, 1 = front-right + hind-left
  int goal = 0;
  Vec3 rest;           // paw in the bind pose, model space
  Vec3 hip;            // upper-leg joint in the bind pose, model space
  float reach = 0.0f;  // summed segment lengths, upper leg to paw
  Vec3 planted, from, to, current, home, ray_origin;
  bool stepping = false;
  bool hit = false;
  float t = 0.0f;
};

class CreatureScene final : public Scene {
 public:
  CreatureScene();
  void step(float dt, const FrameInput& input) override;
  void draw(const Toggles& t, const View& view) override;
  void ui() override;
  Vec3 focus() const override { return {world_.translation.x, world_.translation.y + 0.55f, world_.translation.z}; }
  void default_camera(OrbitCamera& cam) const override {
    cam.yaw = 1.25f;
    cam.pitch = 0.32f;
    cam.distance = 3.6f;
  }
  std::vector<SkeletonView> skeletons() const override { return {{&s_, model_, world_}}; }
  fd::ModifierPipeline* pipeline() override { return &pipe_; }
  std::vector<fd::PoseModifier*> modifiers() override { return {&ik_}; }
  anim::LayerStack* layers() override { return &layers_; }
  std::vector<std::string> layer_names() const override { return {"base: procedural idle"}; }
  bool set_option(std::string_view key, std::string_view value) override;
  std::string stats() const override {
    char text[128];
    std::snprintf(text, sizeof text, "worst leg IK error %.1f mm, frames with an unreachable foot %d",
                  dbl(worst_error_ * 1000.0f), unreachable_frames_);
    return text;
  }

 private:
  void set_terrain(TerrainKind kind);
  void place_feet();
  Vec3 ground_point(Vec3 p, Vec3* ray_origin, bool* hit) const;

  fd::Skeleton s_;
  anim::ProceduralSource idle_;
  anim::LayerStack layers_;
  Terrain terrain_;
  ik::IKRig ik_;
  fd::ModifierPipeline pipe_;
  std::vector<Transform> local_, model_;
  Transform world_;
  std::vector<float> masses_;
  Mannequin body_;
  std::array<Leg, 4> legs_ = {{{"front_upper_l", "front_paw_l", 0},
                               {"front_upper_r", "front_paw_r", 1},
                               {"hind_upper_l", "hind_paw_l", 1},
                               {"hind_upper_r", "hind_paw_r", 0}}};

  Vec3 position_, velocity_;
  float yaw_ = 0.0f;
  float worst_error_ = 0.0f;
  int unreachable_frames_ = 0;
  float drop_ = 0.0f, drop_vel_ = 0.0f, crouch_ = 0.04f;
  float height_ = 0.0f, height_vel_ = 0.0f, pitch_ = 0.0f, pitch_vel_ = 0.0f, roll_ = 0.0f, roll_vel_ = 0.0f;
  bool auto_walk_ = true, poles_ = false;
  float speed_ = 0.9f, radius_ = 2.4f;
  float step_threshold_ = 0.2f, step_time_ = 0.26f, step_height_ = 0.1f;
};

CreatureScene::CreatureScene()
    : s_(fd::rigs::quadruped(fd::rigs::BindStyle::BoneAligned)),
      idle_(creature_idle),
      layers_(s_),
      local_(s_.bone_count()),
      model_(s_.bone_count()),
      masses_(proc::default_masses(s_)),
      body_(s_) {
  layers_.add_layer({"base", &idle_, anim::LayerMode::Override, {}, 1.0f, {}});
  const auto bind = s_.bind_model();
  for (Leg& leg : legs_) {
    leg.rest = bind[static_cast<std::size_t>(s_.find(leg.paw))].translation;
    leg.hip = bind[static_cast<std::size_t>(s_.find(leg.upper))].translation;
    ik::Goal g;
    g.name = leg.paw;
    g.solver = ik::SolverType::Fabrik;
    if (auto chain = ik::Chain::from_names(s_, leg.upper, leg.paw)) g.chain = chain.value();
    leg.reach = g.chain.length(bind);
    g.space = ik::Space::World;
    g.max_iterations = 20;
    g.tolerance = 2e-3f;
    if (auto added = ik_.add_goal(s_, g)) {
      leg.goal = added.value();
    } else {
      check(added.status(), "leg IK goal");
    }
  }
  pipe_.add(&ik_);
  set_terrain(TerrainKind::Bumps);
}

void CreatureScene::set_terrain(TerrainKind kind) {
  terrain_.set(kind, 0.3f);
  position_ = {radius_, 0.0f, 0.0f};
  velocity_ = {};
  yaw_ = 0.0f;
  height_ = terrain_.height(position_.x, position_.z);
  height_vel_ = pitch_ = pitch_vel_ = roll_ = roll_vel_ = 0.0f;
  drop_ = crouch_;
  drop_vel_ = 0.0f;
  place_feet();
}

bool CreatureScene::set_option(std::string_view key, std::string_view value) {
  if (key == "terrain") {
    for (int i = 0; i < 4; ++i) {
      if (value == kTerrainNames[i]) {
        set_terrain(static_cast<TerrainKind>(i));
        return true;
      }
    }
  }
  return false;
}

Vec3 CreatureScene::ground_point(Vec3 p, Vec3* ray_origin, bool* hit) const {
  const Vec3 origin{p.x, height_ + 0.8f, p.z};
  if (ray_origin) *ray_origin = origin;
  if (auto h = terrain_.query()->raycast(origin, -Vec3::unit_y(), 2.0f)) {
    if (hit) *hit = true;
    return h->point;
  }
  if (hit) *hit = false;
  return {p.x, terrain_.height(p.x, p.z), p.z};
}

void CreatureScene::place_feet() {
  const Transform flat{fd::from_axis_angle(Vec3::unit_y(), yaw_), {position_.x, 0.0f, position_.z}, Vec3::one()};
  for (Leg& leg : legs_) {
    leg.home = ground_point(fd::transform_point(flat, leg.rest), &leg.ray_origin, &leg.hit);
    leg.planted = leg.current = leg.home;
    leg.stepping = false;
  }
}

void CreatureScene::step(float dt, const FrameInput& input) {
  // Root motion: follow a circle, or the keys.
  if (fd::length_sq(input.move) > 0.01f) auto_walk_ = false;
  Vec3 desired;
  if (auto_walk_) {
    Vec3 r = position_;
    r.y = 0.0f;
    const Vec3 radial = fd::normalize(r, Vec3::unit_x());
    const Vec3 tangent = fd::cross(radial, Vec3::unit_y());
    const float correction = fd::clamp((radius_ - fd::length(r)) * 1.5f, -1.0f, 1.0f);
    desired = fd::normalize(tangent + radial * correction, tangent) * speed_;
  } else {
    desired = input.move * (speed_ * (input.run ? 2.0f : 1.0f));
  }
  const float accel = 1.0f - std::exp(-dt * 4.0f);
  velocity_ = fd::lerp(velocity_, desired, accel);
  position_ = terrain_.clamp_inside(position_ + velocity_ * dt, 1.0f);
  if (fd::length_sq(velocity_) > 1e-3f) {
    const float target_yaw = std::atan2(velocity_.x, velocity_.z);
    yaw_ += fd::wrap_angle(target_yaw - yaw_) * (1.0f - std::exp(-dt * 5.0f));
  }

  // Body height and tilt from the ground under the four hips.
  const Quat yaw_rot = fd::from_axis_angle(Vec3::unit_y(), yaw_);
  const Transform flat{yaw_rot, {position_.x, 0.0f, position_.z}, Vec3::one()};
  float h[4];
  for (std::size_t i = 0; i < 4; ++i) {
    const Vec3 hip = fd::transform_point(flat, legs_[i].hip);
    h[i] = terrain_.height(hip.x, hip.z);
  }
  const float body_length = legs_[0].hip.z - legs_[2].hip.z;
  const float body_width = legs_[0].hip.x - legs_[1].hip.x;
  proc::spring_damper(height_, height_vel_, 0.25f * (h[0] + h[1] + h[2] + h[3]), 0.12f, dt);
  proc::spring_damper(pitch_, pitch_vel_, -std::atan2(0.5f * (h[0] + h[1] - h[2] - h[3]), body_length), 0.15f, dt);
  proc::spring_damper(roll_, roll_vel_, 0.5f * std::atan2(0.5f * (h[0] + h[2] - h[1] - h[3]), body_width), 0.15f, dt);
  world_ = Transform{fd::normalize(yaw_rot * fd::from_axis_angle(Vec3::unit_x(), pitch_) *
                                   fd::from_axis_angle(Vec3::unit_z(), roll_)),
                     {position_.x, height_, position_.z}, Vec3::one()};

  auto t0 = Clock::now();
  layers_.advance(dt);
  layers_.evaluate(local_);
  fd::local_to_model(s_, local_, model_);
  timings.anim_ms = ms_since(t0);

  // Gait: feet stay planted until the body leaves them behind; diagonal pairs step in turn.
  bool any_stepping = false;
  float error[2] = {0.0f, 0.0f};
  for (Leg& leg : legs_) {
    const Vec3 home = fd::transform_point(flat, leg.rest) + velocity_ * (step_time_ * 0.6f);
    leg.home = ground_point(home, &leg.ray_origin, &leg.hit);
    any_stepping = any_stepping || leg.stepping;
    Vec3 d = leg.home - leg.planted;
    d.y = 0.0f;
    error[leg.group] = std::max(error[leg.group], fd::length(d));
  }
  if (!any_stepping) {
    const int g = error[0] >= error[1] ? 0 : 1;
    const bool moving = fd::length_sq(velocity_) > 0.01f;
    if (error[g] > (moving ? step_threshold_ : 0.04f)) {
      for (Leg& leg : legs_) {
        if (leg.group != g) continue;
        leg.stepping = true;
        leg.t = 0.0f;
        leg.from = leg.planted;
      }
    }
  }
  for (Leg& leg : legs_) {
    if (leg.stepping) {
      leg.t = std::min(1.0f, leg.t + dt / step_time_);
      leg.to = leg.home;  // keeps tracking the landing point while in the air
      const float s = fd::smoothstep(leg.t);
      leg.current = fd::lerp(leg.from, leg.to, s) + Vec3::unit_y() * (step_height_ * std::sin(fd::kPi * leg.t));
      if (leg.t >= 1.0f) {
        leg.stepping = false;
        leg.planted = leg.to;
      }
    } else {
      leg.current = leg.planted;
    }
  }
  // The bind-pose legs are almost straight, so lower the body whenever a foot target is out of
  // reach (plus a small constant crouch); without this a foot on lower ground cannot be reached.
  float shortfall = 0.0f;
  for (const Leg& leg : legs_) {
    const Vec3 hip = fd::transform_point(world_, leg.hip);
    shortfall = std::max(shortfall, fd::distance(hip, leg.current + Vec3{0.0f, leg.rest.y, 0.0f}) - 0.97f * leg.reach);
  }
  const float drop_goal = shortfall + crouch_;
  if (drop_goal > drop_) {
    drop_ = drop_goal;  // never let a foot go out of reach while easing in
    drop_vel_ = 0.0f;
  } else {
    proc::spring_damper(drop_, drop_vel_, drop_goal, 0.15f, dt);
  }
  world_.translation.y -= drop_;
  for (Leg& leg : legs_) {
    ik::Goal& goal = ik_.goal(leg.goal);
    goal.target = leg.current + Vec3{0.0f, leg.rest.y, 0.0f};
    if (poles_) {
      // Front elbows fold back, hind knees forward.
      const bool front = leg.rest.z > 0.0f;
      goal.pole = fd::transform_point(world_, leg.hip + Vec3{0.0f, -0.3f, front ? -0.5f : 0.5f});
    } else {
      goal.pole.reset();
    }
  }

  t0 = Clock::now();
  fd::PoseContext ctx{&s_, local_, model_, world_, dt};
  pipe_.run(ctx);
  timings.pipeline_ms = ms_since(t0);
  timings.attach_ms = 0.0;
  bool unreachable = false;
  for (const Leg& leg : legs_) {
    const ik::SolveResult& r = ik_.goal(leg.goal).last_result;
    worst_error_ = std::max(worst_error_, r.error);
    unreachable = unreachable || !r.reachable;
  }
  if (unreachable) ++unreachable_frames_;
}

void CreatureScene::draw(const Toggles& t, const View&) {
  terrain_.draw();
  if (t.mannequin) body_.draw(model_, world_);

  gfx::begin_overlay();
  if (t.foot_rays) {
    for (const Leg& leg : legs_) {
      gfx::line(leg.ray_origin, leg.home, palette::kRay, 1.5f);
      if (leg.hit) gfx::cross(leg.home, 0.05f, palette::kHit, 2.5f);
    }
  }
  if (t.ik_targets) {
    for (const Leg& leg : legs_) {
      const ik::Goal& g = ik_.goal(leg.goal);
      gfx::dot(g.target, 0.03f, leg.stepping ? palette::kAim : palette::kTarget);
      if (leg.stepping) gfx::line(leg.from, leg.to, palette::kAim, 1.5f);
      if (g.pole) gfx::dot(*g.pole, 0.02f, palette::kPole);
    }
  }
  if (t.balance) {
    std::vector<proc::Vec2> planted;
    for (const Leg& leg : legs_) {
      if (!leg.stepping) planted.push_back({leg.planted.x, leg.planted.z});
    }
    const Vec3 com = fd::transform_point(world_, proc::center_of_mass(s_, model_, masses_));
    draw_com_and_support(com, proc::convex_hull(planted), terrain_);
  }
  if (t.trajectory) {
    const Vec3 from = world_.translation + Vec3{0.0f, 0.05f, 0.0f};
    gfx::arrow(from, from + velocity_ * 0.8f, palette::kTrajectory, 3.0f);
  }
  gfx::end_overlay();
}

void CreatureScene::ui() {
  int terrain = static_cast<int>(terrain_.kind());
  if (ImGui::Combo("Terrain", &terrain, kTerrainNames, 4)) set_terrain(static_cast<TerrainKind>(terrain));
  ImGui::Checkbox("Auto walk (circle)", &auto_walk_);
  ImGui::TextDisabled("WASD / arrows steer, Shift trots faster");
  ImGui::SliderFloat("Speed", &speed_, 0.0f, 2.0f, "%.2f m/s");
  ImGui::SliderFloat("Circle radius", &radius_, 1.0f, 4.0f, "%.2f m");
  ImGui::SeparatorText("Gait");
  ImGui::SliderFloat("Step threshold", &step_threshold_, 0.05f, 0.5f, "%.2f m");
  ImGui::SliderFloat("Step time", &step_time_, 0.1f, 0.6f, "%.2f s");
  ImGui::SliderFloat("Step height", &step_height_, 0.0f, 0.3f, "%.2f m");
  ImGui::SliderFloat("Crouch", &crouch_, 0.0f, 0.2f, "%.2f m");
  ImGui::Checkbox("Knee poles", &poles_);
  ImGui::SeparatorText("Legs (FABRIK, upper leg to paw)");
  if (ImGui::BeginTable("legs", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
    ImGui::TableSetupColumn("leg");
    ImGui::TableSetupColumn("state");
    ImGui::TableSetupColumn("error");
    ImGui::TableSetupColumn("iter");
    ImGui::TableHeadersRow();
    for (const Leg& leg : legs_) {
      const ik::SolveResult& r = ik_.goal(leg.goal).last_result;
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(leg.paw);
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(leg.stepping ? "stepping" : "planted");
      ImGui::TableNextColumn();
      ImGui::Text("%.1f mm", dbl(r.error * 1000.0f));
      ImGui::TableNextColumn();
      ImGui::Text("%d", r.iterations);
    }
    ImGui::EndTable();
  }
  ImGui::Text("Body height %.2f m (reach drop %.3f m)", dbl(world_.translation.y), dbl(drop_));
  ImGui::Text("Body pitch %.1f deg, roll %.1f deg", dbl(fd::rad_to_deg(pitch_)), dbl(fd::rad_to_deg(roll_)));
}

}  // namespace

std::unique_ptr<Scene> make_creature_scene() { return std::make_unique<CreatureScene>(); }

}  // namespace demo
