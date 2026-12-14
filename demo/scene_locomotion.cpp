// Locomotion: a rifle-carrying humanoid on uneven ground. State machine (idle -> walk/run blend
// space) plus an additive lean layer, then the procedural pipeline: orientation warp, lean,
// balance, foot placement, head aim, right-hand IK holding the rifle and a left-hand grip on
// its fore-grip. The rifle is an attachment on a hand socket (or slung on a back socket).
#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "fd/anim/state_machine.hpp"
#include "fd/attach/attachment.hpp"
#include "fd/ik/ik_rig.hpp"
#include "fd/interaction/grip.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd/procedural/aim.hpp"
#include "fd/procedural/locomotion.hpp"
#include "fd/procedural/spring.hpp"
#include "scenes.hpp"

namespace demo {

namespace {

using fd::BoneIndex;
using fd::Quat;
using fd::Transform;
using fd::Vec3;
namespace anim = fd::anim;
namespace proc = fd::proc;

Vec3 bone_forward_local(const fd::Skeleton& s, BoneIndex b) {
  return fd::rotate(fd::conjugate(s.bind_model()[static_cast<std::size_t>(b)].rotation), Vec3::unit_z());
}

void draw_rifle(const Transform& f) {
  const auto part = [&](Vec3 center, Vec3 half, Color c) { gfx::box(f * Transform::from_translation(center), half, c); };
  part({0.0f, -0.035f, -0.01f}, {0.014f, 0.045f, 0.02f}, palette::kFurniture);  // pistol grip (origin = hand)
  part({0.0f, 0.045f, 0.03f}, {0.024f, 0.035f, 0.12f}, palette::kGunMetal);     // receiver
  part({0.0f, 0.035f, -0.2f}, {0.02f, 0.045f, 0.11f}, palette::kFurniture);     // stock
  part({0.0f, 0.05f, 0.27f}, {0.028f, 0.028f, 0.12f}, palette::kFurniture);     // handguard
  part({0.0f, 0.055f, 0.5f}, {0.009f, 0.009f, 0.12f}, palette::kGunMetal);      // barrel
  part({0.0f, -0.04f, 0.1f}, {0.013f, 0.06f, 0.025f}, palette::kGunMetal);      // magazine
}

void draw_scope(const Transform& f) {
  gfx::capsule(fd::transform_point(f, {0.0f, 0.0f, -0.07f}), fd::transform_point(f, {0.0f, 0.0f, 0.08f}), 0.022f,
               {0.12f, 0.13f, 0.14f});
}

class LocomotionScene final : public Scene {
 public:
  LocomotionScene();

  void step(float dt, const FrameInput& input) override;
  void draw(const Toggles& t, const View& view) override;
  void ui() override;
  Vec3 focus() const override { return world_.translation + Vec3{0.0f, 1.0f, 0.0f}; }
  void default_camera(OrbitCamera& cam) const override {
    cam.yaw = 1.05f;
    cam.pitch = 0.3f;
    cam.distance = 5.2f;
  }
  std::vector<SkeletonView> skeletons() const override { return {{&s_, model_, world_}}; }
  fd::ModifierPipeline* pipeline() override { return &pipe_; }
  std::vector<fd::PoseModifier*> modifiers() override { return {&warp_, &lean_, &balance_, &feet_, &aim_, &ik_, &grip_}; }
  anim::LayerStack* layers() override { return &layers_; }
  std::vector<std::string> layer_names() const override { return {"base (state machine)", "lean (additive)"}; }
  bool set_option(std::string_view key, std::string_view value) override;
  std::string stats() const override {
    char text[160];
    std::snprintf(text, sizeof text, "worst rifle-hand IK error %.1f mm, pipeline faults %d, final height %.2f m",
                  dbl(worst_hand_error_ * 1000.0f), pipe_.fault_count(), dbl(world_.translation.y));
    return text;
  }

 private:
  BoneIndex bone(const char* name) const { return s_.find(name); }
  void set_terrain(TerrainKind kind);
  void set_rifle(bool hold);

  fd::Skeleton s_;
  anim::AnimationClip idle_, walk_, run_, lean_clip_;
  anim::StateMachine sm_;
  anim::BlendSpace1D* blend_ = nullptr;
  anim::ClipPlayer lean_player_;
  anim::LayerStack layers_;

  Terrain terrain_;
  std::vector<proc::LegSetup> legs_;
  proc::FootPlacement feet_;
  proc::BalanceModifier balance_;
  proc::LeanModifier lean_;
  proc::OrientationWarp warp_;
  proc::AimModifier aim_;
  fd::ik::IKRig ik_;
  fd::interact::GripController grip_;
  fd::ModifierPipeline pipe_;

  fd::attach::SocketSet sockets_;
  fd::attach::AttachmentSystem attachments_;
  fd::attach::OwnerId owner_ = fd::attach::kNoOwner;
  fd::attach::AttachmentHandle rifle_, scope_;
  fd::interact::GripTarget fore_grip_;
  int rifle_goal_ = 0;
  float rifle_weight_ = 1.0f;
  float worst_hand_error_ = 0.0f;

  proc::LocomotionController controller_;
  std::vector<Transform> local_, model_;
  Transform world_;
  float root_height_ = 0.0f, root_height_vel_ = 0.0f;
  Vec3 desired_velocity_;
  float desired_yaw_ = 0.0f;
  Mannequin body_;

  bool auto_walk_ = true, running_ = false, strafe_ = false, hold_rifle_ = true;
  float walk_speed_ = 1.4f, run_speed_ = 3.5f, circle_radius_ = 2.6f;
  Vec3 circle_center_{0.0f, 0.0f, 1.2f};
  Vec3 aim_target_{0.6f, 1.6f, 1.4f};
};

LocomotionScene::LocomotionScene()
    : s_(fd::rigs::humanoid(fd::rigs::BindStyle::BoneAligned)),
      idle_(fd::rigs::idle_clip(s_)),
      walk_(fd::rigs::locomotion_clip(s_, fd::rigs::walk_params())),
      run_(fd::rigs::locomotion_clip(s_, fd::rigs::run_params())),
      lean_clip_(fd::rigs::lean_pose_clip(s_, 0.12f, 0.0f)),
      lean_player_(&lean_clip_),
      layers_(s_),
      legs_{{bone("thigh_l"), bone("calf_l"), bone("foot_l"), 0.08f, Vec3::unit_z()},
            {bone("thigh_r"), bone("calf_r"), bone("foot_r"), 0.08f, Vec3::unit_z()}},
      feet_(bone("pelvis"), legs_, nullptr),
      balance_(s_, bone("pelvis"), {bone("foot_l"), bone("ball_l"), bone("foot_r"), bone("ball_r")}, legs_),
      lean_({bone("spine_01"), bone("spine_02")}, {0.5f, 0.5f}),
      warp_(bone("pelvis"), {bone("spine_01"), bone("spine_02"), bone("spine_03")}, {0.3f, 0.3f, 0.4f}),
      aim_({bone("neck"), bone("head")}, {0.4f, 0.6f}, bone("head"), bone_forward_local(s_, bone("head"))),
      grip_({bone("upperarm_l"), bone("lowerarm_l"), bone("hand_l"), {}, {}},
            {bone("upperarm_r"), bone("lowerarm_r"), bone("hand_r"), {}, {}}),
      local_(s_.bone_count()),
      model_(s_.bone_count()),
      body_(s_) {
  // Animation graph: idle <-> move (phase-synced walk/run blend space), plus an additive lean.
  const anim::StateId idle = sm_.add_state("idle", std::make_unique<anim::ClipPlayer>(&idle_));
  auto blend = std::make_unique<anim::BlendSpace1D>();
  blend->add(&walk_, walk_speed_);
  blend->add(&run_, run_speed_);
  blend_ = blend.get();
  const anim::StateId moving = sm_.add_state("move", std::move(blend));
  sm_.add_transition({idle, moving, 0.25f, [](const anim::Parameters& p) { return p.get("speed") > 0.2f; }, 0, true, true});
  sm_.add_transition({moving, idle, 0.3f, [](const anim::Parameters& p) { return p.get("speed") <= 0.2f; }, 0, false, true});
  sm_.start(idle);
  layers_.add_layer({"base", &sm_, anim::LayerMode::Override, {}, 1.0f, {}});
  layers_.add_layer({"lean", &lean_player_, anim::LayerMode::Additive, fd::BoneMask::subtree(s_, bone("spine_01")), 0.4f, {}});

  // Where the rifle sits while held (model space): turned 30 degrees across the body, muzzle
  // down 12 degrees, right hand at the pistol grip in front of the chest.
  const auto bind = s_.bind_model();
  const Quat rifle_rot = fd::from_axis_angle(Vec3::unit_y(), fd::deg_to_rad(30.0f)) *
                         fd::from_axis_angle(Vec3::unit_x(), fd::deg_to_rad(12.0f));
  // T-pose right hand: fingers along -X, palm down. Held: fingers along the rifle, palm inward.
  const Quat right_hand_turn = fd::from_basis({0.0f, 0.0f, -1.0f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f});
  const Transform hand_goal{
      fd::normalize(rifle_rot * right_hand_turn * bind[static_cast<std::size_t>(bone("hand_r"))].rotation),
      {-0.13f, 1.25f, 0.15f}, Vec3::one()};
  const Transform rifle_held{rifle_rot, hand_goal.translation + fd::rotate(rifle_rot, Vec3{0.025f, 0.0f, 0.06f}),
                             Vec3::one()};
  const Transform rifle_in_hand = fd::to_local(hand_goal, rifle_held);
  // Slung: diagonally across the back, muzzle up over the right shoulder.
  const Transform rifle_slung{fd::look_rotation(fd::normalize(Vec3{-0.55f, 0.8f, 0.0f}), -Vec3::unit_z()),
                              {0.12f, 1.05f, -0.2f}, Vec3::one()};
  check(sockets_.add(s_, "rifle", "hand_r", rifle_in_hand), "rifle socket");
  check(sockets_.add(s_, "back", "spine_03", fd::to_local(bind[static_cast<std::size_t>(bone("spine_03"))], rifle_slung)),
        "back socket");
  owner_ = attachments_.register_owner(&sockets_);
  rifle_ = attachments_.create("rifle");
  scope_ = attachments_.create("scope");
  check(attachments_.attach_to_socket(rifle_, owner_, "rifle"), "attach rifle");
  fd::attach::AttachParams scope_params;
  scope_params.offset = Transform::from_translation({0.0f, 0.105f, 0.03f});
  check(attachments_.attach_to_attachment(scope_, rifle_, scope_params), "attach scope");

  // Right arm: two-bone IK to the pistol grip, hand orientation included.
  fd::ik::Goal goal;
  goal.name = "rifle_hand_r";
  goal.solver = fd::ik::SolverType::TwoBone;
  if (auto chain = fd::ik::Chain::from_names(s_, "upperarm_r", "hand_r")) goal.chain = chain.value();
  goal.space = fd::ik::Space::Model;
  goal.target = hand_goal.translation;
  goal.tip_rotation = hand_goal.rotation;
  goal.pole = Vec3{-0.6f, 0.7f, -0.15f};
  if (auto added = ik_.add_goal(s_, goal)) {
    rifle_goal_ = added.value();
  } else {
    check(added.status(), "rifle IK goal");
  }

  // Left hand: palm up under the handguard, evaluated from this frame's right hand (zero lag).
  // T-pose left hand: fingers along +X, palm down; turned half a turn about Z.
  fore_grip_.space = fd::interact::GripTarget::Space::Bone;
  fore_grip_.bone = bone("hand_r");
  fore_grip_.object = rifle_in_hand;
  fore_grip_.grip = Transform{fd::normalize(fd::from_axis_angle(Vec3::unit_z(), fd::kPi) *
                                            bind[static_cast<std::size_t>(bone("hand_l"))].rotation),
                              {0.06f, 0.0f, 0.24f}, Vec3::one()};
  grip_.grab(fd::interact::Hand::Left, fore_grip_, 0.0f);

  int priority = 0;
  for (fd::PoseModifier* m : modifiers()) {
    m->priority = priority++;
    pipe_.add(m);
  }
  set_terrain(TerrainKind::Stairs);
}

void LocomotionScene::set_terrain(TerrainKind kind) {
  terrain_.set(kind);
  feet_.set_ground(terrain_.query());
  feet_.reset();
  // Start at the near side of the circle, on flat ground, walking towards the climb.
  const Vec3 start = circle_center_ - Vec3{0.0f, 0.0f, circle_radius_};
  controller_.teleport(start, fd::kHalfPi);
  root_height_ = terrain_.height(start.x, start.z);
  root_height_vel_ = 0.0f;
}

void LocomotionScene::set_rifle(bool hold) {
  hold_rifle_ = hold;
  if (hold) {
    check(attachments_.attach_to_socket(rifle_, owner_, "rifle"), "attach rifle to hand");
    grip_.grab(fd::interact::Hand::Left, fore_grip_, 0.3f);
  } else {
    check(attachments_.attach_to_socket(rifle_, owner_, "back"), "sling rifle");
    grip_.release(fd::interact::Hand::Left, 0.3f);
  }
}

bool LocomotionScene::set_option(std::string_view key, std::string_view value) {
  if (key == "terrain") {
    for (int i = 0; i < 4; ++i) {
      if (value == kTerrainNames[i]) {
        set_terrain(static_cast<TerrainKind>(i));
        return true;
      }
    }
    return false;
  }
  if (key == "rifle") {
    set_rifle(value != "0");
    return true;
  }
  if (key == "strafe") {
    strafe_ = value != "0";
    return true;
  }
  if (key == "run") {
    running_ = value != "0";
    return true;
  }
  return false;
}

void LocomotionScene::step(float dt, const FrameInput& input) {
  if (fd::length_sq(input.move) > 0.01f) auto_walk_ = false;
  const float speed = (input.run || running_) ? run_speed_ : walk_speed_;
  Vec3 desired;
  if (auto_walk_) {
    // Follow a circle: tangent plus a radial correction back onto it.
    Vec3 r = controller_.position - circle_center_;
    r.y = 0.0f;
    const Vec3 radial = fd::normalize(r, Vec3::unit_x());
    const Vec3 tangent = fd::cross(radial, Vec3::unit_y());
    const float correction = fd::clamp((circle_radius_ - fd::length(r)) * 1.5f, -1.0f, 1.0f);
    desired = fd::normalize(tangent + radial * correction, tangent) * speed;
  } else {
    desired = input.move * speed;
  }
  float yaw = controller_.yaw;
  if (fd::length_sq(desired) > 1e-4f) yaw = std::atan2(desired.x, desired.z);
  if (strafe_) {
    const Vec3 d = aim_target_ - controller_.position;
    yaw = std::atan2(d.x, d.z);
  }
  desired_velocity_ = desired;
  desired_yaw_ = yaw;
  controller_.update(desired, yaw, dt);
  controller_.position = terrain_.clamp_inside(controller_.position, 0.8f);

  const float v = fd::length(controller_.velocity);
  sm_.params().set("speed", v);
  blend_->set_parameter(v);

  auto t0 = Clock::now();
  layers_.advance(dt);
  layers_.evaluate(local_);
  fd::local_to_model(s_, local_, model_);
  timings.anim_ms = ms_since(t0);

  world_ = controller_.root();
  proc::spring_damper(root_height_, root_height_vel_, terrain_.height(world_.translation.x, world_.translation.z), 0.1f, dt);
  world_.translation.y = root_height_;

  lean_.acceleration = controller_.acceleration;
  warp_.angle = proc::OrientationWarp::angle_for(controller_.yaw, controller_.velocity);
  aim_.target = aim_target_;
  const float rifle_goal = hold_rifle_ ? 1.0f : 0.0f;
  rifle_weight_ += fd::clamp(rifle_goal - rifle_weight_, -dt / 0.3f, dt / 0.3f);
  ik_.goal(rifle_goal_).weight = rifle_weight_;
  ik_.goal(rifle_goal_).enabled = rifle_weight_ > 0.0f;

  t0 = Clock::now();
  fd::PoseContext ctx{&s_, local_, model_, world_, dt};
  pipe_.run(ctx);
  timings.pipeline_ms = ms_since(t0);
  if (rifle_weight_ >= 1.0f) worst_hand_error_ = std::max(worst_hand_error_, ik_.goal(rifle_goal_).last_result.error);

  t0 = Clock::now();
  check(attachments_.set_owner_pose(owner_, world_, model_), "set_owner_pose");
  attachments_.update();
  timings.attach_ms = ms_since(t0);
}

void LocomotionScene::draw(const Toggles& t, const View& view) {
  terrain_.draw();
  if (t.mannequin) body_.draw(model_, world_);
  if (t.attachments) {
    if (auto w = attachments_.world(rifle_)) draw_rifle(w.value());
    if (auto w = attachments_.world(scope_)) draw_scope(w.value());
  }
  gfx::sphere(aim_target_, 0.06f, palette::kAim);

  gfx::begin_overlay();
  const Vec3 head = fd::transform_point(world_, model_[static_cast<std::size_t>(bone("head"))].translation);
  if (t.ik_targets) {
    gfx::line(head, aim_target_, {1.0f, 0.55f, 0.1f, 0.6f}, 1.5f);
    const fd::ik::Goal& g = ik_.goal(rifle_goal_);
    if (rifle_weight_ > 0.01f) {
      const Vec3 elbow = fd::transform_point(world_, model_[static_cast<std::size_t>(bone("lowerarm_r"))].translation);
      gfx::dot(fd::transform_point(world_, g.target), 0.022f, palette::kTarget);
      if (g.pole) {
        const Vec3 pole = fd::transform_point(world_, *g.pole);
        gfx::line(elbow, pole, palette::kPole, 1.5f);
        gfx::dot(pole, 0.02f, palette::kPole);
      }
    }
    if (grip_.grip_weight(fd::interact::Hand::Left) > 0.01f) {
      const Transform palm = grip_.palm_goal(fd::interact::Hand::Left);
      gfx::triad(palm, 0.08f);
      gfx::dot(palm.translation, 0.018f, palette::kTarget);
    }
  }
  if (t.sockets) {
    for (int i = 0; i < static_cast<int>(sockets_.size()); ++i) {
      const Transform st = world_ * sockets_.model_transform(i, model_);
      gfx::triad(st, 0.12f);
      view.label(st.translation + Vec3{0.0f, 0.07f, 0.0f}, sockets_.socket(i).name, {0.85f, 0.9f, 1.0f});
    }
  }
  if (t.balance) draw_com_and_support(balance_.debug().com, balance_.debug().support, terrain_);
  if (t.foot_rays) draw_foot_debug(feet_);
  if (t.trajectory) {
    constexpr float kTimes[] = {0.2f, 0.4f, 0.6f, 0.8f, 1.0f};
    Vec3 pos[5];
    float yaws[5];
    controller_.predict(desired_velocity_, desired_yaw_, kTimes, pos, yaws);
    std::vector<Vec3> path = {controller_.position};
    path.insert(path.end(), std::begin(pos), std::end(pos));
    for (Vec3& p : path) p.y = terrain_.height(p.x, p.z) + 0.03f;
    gfx::polyline(path, palette::kTrajectory, false, 3.0f);
    for (int i = 0; i < 5; ++i) {
      const Vec3 p = path[static_cast<std::size_t>(i + 1)];
      gfx::dot(p, 0.025f, palette::kTrajectory);
      gfx::arrow(p, p + Vec3{std::sin(yaws[i]), 0.0f, std::cos(yaws[i])} * 0.22f, palette::kTrajectory, 2.0f);
    }
  }
  gfx::end_overlay();
}

void LocomotionScene::ui() {
  int terrain = static_cast<int>(terrain_.kind());
  if (ImGui::Combo("Terrain", &terrain, kTerrainNames, 4)) set_terrain(static_cast<TerrainKind>(terrain));
  ImGui::Checkbox("Auto walk (circle)", &auto_walk_);
  ImGui::SameLine();
  ImGui::Checkbox("Run", &running_);
  ImGui::TextDisabled("WASD / arrows steer (camera-relative), Shift runs");
  ImGui::Checkbox("Strafe: face the aim target", &strafe_);
  if (ImGui::Checkbox("Hold rifle (else slung on back)", &hold_rifle_)) set_rifle(hold_rifle_);
  ImGui::SliderFloat("Walk speed", &walk_speed_, 0.5f, 2.5f, "%.2f m/s");
  ImGui::SliderFloat("Run speed", &run_speed_, 2.5f, 5.0f, "%.2f m/s");
  ImGui::SliderFloat("Circle radius", &circle_radius_, 1.0f, 3.2f, "%.2f m");
  ImGui::DragFloat3("Aim target", &aim_target_.x, 0.02f);

  ImGui::SeparatorText("State");
  const float v = fd::length(controller_.velocity);
  ImGui::Text("State: %s%s", sm_.state_name(sm_.current_state()).c_str(), sm_.in_transition() ? " (cross-fading)" : "");
  ImGui::Text("Speed %.2f m/s, yaw %.0f deg", dbl(v), dbl(fd::rad_to_deg(controller_.yaw)));
  ImGui::Text("Blend space: walk %.2f  run %.2f", dbl(blend_->weight(0)), dbl(blend_->weight(1)));
  ImGui::Text("Pelvis offset %.3f m", dbl(feet_.pelvis_offset()));
  for (std::size_t i = 0; i < feet_.debug().size(); ++i) {
    const auto& leg = feet_.debug()[i];
    ImGui::Text("  %s foot: offset %+.3f m, planted %.2f", i == 0 ? "left " : "right", dbl(leg.offset), dbl(leg.plant));
  }
  const auto& bd = balance_.debug();
  ImGui::Text("Balance: COM to edge %+.3f m, shift %.3f m", dbl(bd.imbalance), dbl(fd::length(bd.correction)));
  ImGui::Text("Lean %.1f deg, warp %.1f deg", dbl(fd::rad_to_deg(fd::length(lean_.current_lean()))),
              dbl(fd::rad_to_deg(warp_.current_angle())));
  ImGui::Text("Head aim error %.1f deg", dbl(fd::rad_to_deg(aim_.last_error())));
  const auto& rr = ik_.goal(rifle_goal_).last_result;
  ImGui::Text("Rifle hand IK: error %.1f mm%s", dbl(rr.error * 1000.0f), rr.reachable ? "" : " (out of reach)");
  ImGui::Text("Left-hand grip weight %.2f", dbl(grip_.grip_weight(fd::interact::Hand::Left)));

  ImGui::SeparatorText("Tuning");
  ImGui::Checkbox("Align feet to ground normal", &feet_.settings.align_feet);
  ImGui::SliderFloat("Pelvis halflife", &feet_.settings.pelvis_halflife, 0.01f, 0.4f, "%.2f s");
  ImGui::SliderFloat("Balance margin", &balance_.settings.margin, 0.0f, 0.1f, "%.3f m");
  ImGui::SliderFloat("Lean per m/s^2", &lean_.radians_per_accel, 0.0f, 0.1f, "%.3f rad");
  float aim_limit = fd::rad_to_deg(aim_.max_angle);
  if (ImGui::SliderFloat("Head aim limit", &aim_limit, 0.0f, 120.0f, "%.0f deg")) aim_.max_angle = fd::deg_to_rad(aim_limit);
}

}  // namespace

std::unique_ptr<Scene> make_locomotion_scene() { return std::make_unique<LocomotionScene>(); }

}  // namespace demo
