// FluidDynamics visual debugger.
//
//   fd_demo                                   interactive window
//   fd_demo --scene physics --frames 72 --hit-at-frame 60 --capture out.png
//                                             fixed 1/60 s steps, writes the back buffer, exits
//
// Options: --scene locomotion|ik|physics|creature, --frames N, --capture path.png,
// --hit-at-frame N (scripted event: the physics scene's hit), --terrain flat|stairs|slope|bumps,
// --set key=value (scene option), --camera yaw,pitch,distance (degrees, metres), --visible,
// --show / --hide a,b,... (mannequin, skeleton, ik, sockets, attachments, ragdoll, balance, rays,
// trajectory).
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl2.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "draw.hpp"
#include "png.hpp"
#include "scenes.hpp"

namespace {

using demo::dbl;
using fd::Vec3;

constexpr int kWindowWidth = 1600;
constexpr int kWindowHeight = 900;
constexpr float kFixedStep = 1.0f / 60.0f;
constexpr int kHistory = 120;

struct Options {
  std::string scene = "locomotion";
  int frames = 0;
  std::string capture;
  int hit_at_frame = -1;
  bool visible = false;
  bool camera = false;
  float cam_yaw = 0.0f, cam_pitch = 0.0f, cam_distance = 0.0f;
  std::vector<std::pair<std::string, std::string>> settings;
  std::vector<std::pair<std::string, bool>> toggles;
};

bool* find_toggle(demo::Toggles& t, std::string_view name) {
  if (name == "mannequin") return &t.mannequin;
  if (name == "skeleton") return &t.skeleton;
  if (name == "ik") return &t.ik_targets;
  if (name == "sockets") return &t.sockets;
  if (name == "attachments") return &t.attachments;
  if (name == "ragdoll") return &t.ragdoll;
  if (name == "balance") return &t.balance;
  if (name == "rays") return &t.foot_rays;
  if (name == "trajectory") return &t.trajectory;
  return nullptr;
}

void usage() {
  std::printf(
      "usage: fd_demo [--scene locomotion|ik|physics|creature] [--frames N] [--capture out.png]\n"
      "               [--hit-at-frame N] [--terrain flat|stairs|slope|bumps] [--set key=value]\n"
      "               [--camera yaw,pitch,distance] [--visible] [--show a,b] [--hide a,b]\n");
}

bool parse_args(int argc, char** argv, Options& o) {
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto value = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "fd_demo: %s needs a value\n", a.c_str());
        return {};
      }
      return argv[++i];
    };
    if (a == "--scene") {
      o.scene = value();
    } else if (a == "--frames") {
      o.frames = std::atoi(value().c_str());
    } else if (a == "--capture") {
      o.capture = value();
    } else if (a == "--hit-at-frame") {
      o.hit_at_frame = std::atoi(value().c_str());
    } else if (a == "--terrain") {
      o.settings.emplace_back("terrain", value());
    } else if (a == "--set") {
      const std::string kv = value();
      const auto eq = kv.find('=');
      if (eq == std::string::npos) {
        std::fprintf(stderr, "fd_demo: --set expects key=value\n");
        return false;
      }
      o.settings.emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
    } else if (a == "--camera") {
      // "yaw,pitch,distance" without sscanf (deprecated on MSVC).
      const std::string v = value();
      const char* p = v.c_str();
      char* end = nullptr;
      float* outs[3] = {&o.cam_yaw, &o.cam_pitch, &o.cam_distance};
      int parsed = 0;
      for (float* out : outs) {
        *out = std::strtof(p, &end);
        if (end == p) break;
        ++parsed;
        p = (*end == ',') ? end + 1 : end;
      }
      o.camera = parsed == 3;
      if (!o.camera) {
        std::fprintf(stderr, "fd_demo: --camera expects yaw,pitch,distance\n");
        return false;
      }
    } else if (a == "--show" || a == "--hide") {
      const std::string list = value() + ",";
      std::size_t from = 0;
      for (std::size_t comma = list.find(','); comma != std::string::npos; comma = list.find(',', from)) {
        if (comma > from) o.toggles.emplace_back(list.substr(from, comma - from), a == "--show");
        from = comma + 1;
      }
    } else if (a == "--visible") {
      o.visible = true;
    } else {
      usage();
      return false;
    }
  }
  return true;
}

struct App {
  std::unique_ptr<demo::Scene> scene;
  int scene_index = 0;
  demo::OrbitCamera camera;
  demo::Toggles toggles;
  bool paused = false, step_once = false;
  float time_scale = 1.0f;
  long frame = 0;
  std::array<std::array<float, kHistory>, 4> history{};  // animation, pipeline, attachments, draw
  int history_at = 0;

  void set_scene(int index) {
    scene_index = index;
    scene = demo::make_scene(demo::kSceneNames[index]);
    camera = demo::OrbitCamera{};
    scene->default_camera(camera);
    camera.target = scene->focus();
    frame = 0;
  }
  void record_timings() {
    const demo::Timings& t = scene->timings;
    const double values[4] = {t.anim_ms, t.pipeline_ms, t.attach_ms, t.draw_ms};
    for (std::size_t i = 0; i < 4; ++i) history[i][static_cast<std::size_t>(history_at)] = static_cast<float>(values[i]);
    history_at = (history_at + 1) % kHistory;
  }
};

demo::FrameInput read_input(GLFWwindow* window, const demo::OrbitCamera& cam, const ImGuiIO& io) {
  demo::FrameInput in;
  if (io.WantCaptureKeyboard) return in;
  const auto down = [&](int key) { return glfwGetKey(window, key) == GLFW_PRESS; };
  float forward = 0.0f, right = 0.0f;
  if (down(GLFW_KEY_W) || down(GLFW_KEY_UP)) forward += 1.0f;
  if (down(GLFW_KEY_S) || down(GLFW_KEY_DOWN)) forward -= 1.0f;
  if (down(GLFW_KEY_D) || down(GLFW_KEY_RIGHT)) right += 1.0f;
  if (down(GLFW_KEY_A) || down(GLFW_KEY_LEFT)) right -= 1.0f;
  const Vec3 move = cam.forward_flat() * forward + cam.right_flat() * right;
  in.move = fd::length_sq(move) > 0.0f ? fd::normalize(move) : Vec3{};
  in.run = down(GLFW_KEY_LEFT_SHIFT) || down(GLFW_KEY_RIGHT_SHIFT);
  return in;
}

void handle_camera_mouse(demo::OrbitCamera& cam, const ImGuiIO& io) {
  if (io.WantCaptureMouse) return;
  if (ImGui::IsMouseDown(ImGuiMouseButton_Right)) {
    cam.yaw -= io.MouseDelta.x * 0.006f;
    cam.pitch = std::clamp(cam.pitch + io.MouseDelta.y * 0.006f, -0.15f, 1.5f);
  }
  if (ImGui::IsMouseDown(ImGuiMouseButton_Middle)) {
    const Vec3 forward = fd::normalize(cam.focus() - cam.eye());
    const Vec3 right = fd::normalize(fd::cross(forward, Vec3::unit_y()), Vec3::unit_x());
    const Vec3 up = fd::cross(right, forward);
    cam.pan += (right * -io.MouseDelta.x + up * io.MouseDelta.y) * (cam.distance * 0.0015f);
  }
  if (io.MouseWheel != 0.0f) cam.distance = std::clamp(cam.distance * std::pow(0.88f, io.MouseWheel), 0.8f, 40.0f);
}

void style_imgui() {
  ImGui::StyleColorsDark();
  ImGuiStyle& s = ImGui::GetStyle();
  s.WindowRounding = 6.0f;
  s.FrameRounding = 3.0f;
  s.GrabRounding = 3.0f;
  s.WindowBorderSize = 0.0f;
  s.ItemSpacing = ImVec2(7.0f, 4.0f);
  ImVec4* c = s.Colors;
  c[ImGuiCol_WindowBg] = ImVec4(0.09f, 0.1f, 0.12f, 0.9f);
  c[ImGuiCol_Header] = ImVec4(0.22f, 0.3f, 0.38f, 0.8f);
  c[ImGuiCol_HeaderHovered] = ImVec4(0.28f, 0.38f, 0.48f, 0.9f);
  c[ImGuiCol_FrameBg] = ImVec4(0.17f, 0.19f, 0.23f, 1.0f);
  c[ImGuiCol_CheckMark] = ImVec4(1.0f, 0.78f, 0.3f, 1.0f);
  c[ImGuiCol_SliderGrab] = ImVec4(0.95f, 0.7f, 0.3f, 1.0f);
  c[ImGuiCol_TitleBgActive] = ImVec4(0.15f, 0.2f, 0.27f, 1.0f);
}

void timing_row(const char* label, double ms, const std::array<float, kHistory>& history, int offset) {
  ImGui::Text("%-12s %6.3f ms", label, ms);
  ImGui::SameLine(190.0f);
  const float peak = *std::max_element(history.begin(), history.end());
  ImGui::PlotLines("##t", history.data(), kHistory, offset, nullptr, 0.0f, std::max(peak, 0.05f), ImVec2(-1.0f, 18.0f));
}

void debug_panel(App& app, const ImGuiIO& io) {
  ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_Always);
  ImGui::SetNextWindowSize(ImVec2(370.0f, io.DisplaySize.y - 20.0f), ImGuiCond_Always);
  ImGui::Begin("FluidDynamics debugger", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize);

  int index = app.scene_index;
  if (ImGui::Combo("Scene", &index, demo::kSceneNames, 4)) app.set_scene(index);
  ImGui::TextDisabled("Right-drag orbit, middle-drag pan, wheel zoom");

  if (ImGui::CollapsingHeader("Simulation", ImGuiTreeNodeFlags_DefaultOpen)) {
    ImGui::Checkbox("Pause", &app.paused);
    ImGui::SameLine();
    if (ImGui::Button("Step")) {
      app.paused = true;
      app.step_once = true;
    }
    ImGui::SameLine();
    ImGui::Text("frame %ld", app.frame);
    ImGui::SliderFloat("Time scale", &app.time_scale, 0.05f, 2.0f, "%.2fx");
  }

  if (ImGui::CollapsingHeader("Display", ImGuiTreeNodeFlags_DefaultOpen)) {
    demo::Toggles& t = app.toggles;
    struct Item {
      const char* label;
      bool* value;
    };
    const Item items[] = {{"Mannequin", &t.mannequin},        {"Skeleton", &t.skeleton},
                          {"IK targets + poles", &t.ik_targets}, {"Sockets", &t.sockets},
                          {"Attachments", &t.attachments},    {"Ragdoll", &t.ragdoll},
                          {"COM + support", &t.balance},      {"Foot rays / hits", &t.foot_rays},
                          {"Trajectory", &t.trajectory}};
    if (ImGui::BeginTable("toggles", 2)) {
      for (const Item& item : items) {
        ImGui::TableNextColumn();
        ImGui::Checkbox(item.label, item.value);
      }
      ImGui::EndTable();
    }
  }

  if (ImGui::CollapsingHeader("Frame timings", ImGuiTreeNodeFlags_DefaultOpen)) {
    const demo::Timings& t = app.scene->timings;
    const char* labels[4] = {"Animation", "Pipeline", "Attachments", "Draw (CPU)"};
    const double values[4] = {t.anim_ms, t.pipeline_ms, t.attach_ms, t.draw_ms};
    for (int i = 0; i < 4; ++i) {
      ImGui::PushID(i);
      timing_row(labels[i], values[i], app.history[static_cast<std::size_t>(i)], app.history_at);
      ImGui::PopID();
    }
  }

  if (ImGui::CollapsingHeader("Modifier pipeline", ImGuiTreeNodeFlags_DefaultOpen)) {
    fd::ModifierPipeline* pipe = app.scene->pipeline();
    std::vector<fd::PoseModifier*> mods = app.scene->modifiers();
    std::stable_sort(mods.begin(), mods.end(), [](const fd::PoseModifier* a, const fd::PoseModifier* b) {
      return a->priority < b->priority;
    });
    const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit;
    if (pipe && ImGui::BeginTable("modifiers", 5, flags)) {
      ImGui::TableSetupColumn("on");
      ImGui::TableSetupColumn("modifier", ImGuiTableColumnFlags_WidthStretch);
      ImGui::TableSetupColumn("weight", ImGuiTableColumnFlags_WidthFixed, 62.0f);
      ImGui::TableSetupColumn("status");
      ImGui::TableSetupColumn("max d");
      ImGui::TableHeadersRow();
      for (fd::PoseModifier* m : mods) {
        const fd::ModifierReport* report = nullptr;
        for (const fd::ModifierReport& r : pipe->last_reports()) {
          if (r.name == m->name()) report = &r;
        }
        ImGui::PushID(m);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::Checkbox("##on", &m->enabled);
        ImGui::TableNextColumn();
        const std::string_view name = m->name();
        ImGui::TextUnformatted(name.data(), name.data() + name.size());
        ImGui::TableNextColumn();
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::SliderFloat("##w", &m->weight, 0.0f, 1.0f, "%.2f");
        ImGui::TableNextColumn();
        if (!report || !report->applied) {
          ImGui::TextDisabled("off");
        } else if (report->reverted) {
          ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "REVERTED");
        } else if (report->clamped_bones > 0) {
          ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.3f, 1.0f), "clamp %d", report->clamped_bones);
        } else {
          ImGui::TextColored(ImVec4(0.45f, 0.9f, 0.5f, 1.0f), "applied");
        }
        ImGui::TableNextColumn();
        ImGui::Text("%5.1f deg", report ? dbl(fd::rad_to_deg(report->max_rotation_change)) : 0.0);
        ImGui::PopID();
      }
      ImGui::EndTable();
      ImGui::Text("Reverted runs (non-finite output): %d", pipe->fault_count());
    }
  }

  if (ImGui::CollapsingHeader("Animation layers", ImGuiTreeNodeFlags_DefaultOpen)) {
    fd::anim::LayerStack* layers = app.scene->layers();
    const std::vector<std::string> names = app.scene->layer_names();
    if (!layers) ImGui::TextDisabled("This scene has no layer stack");
    for (int i = 0; layers && i < static_cast<int>(layers->size()); ++i) {
      float w = layers->weight(i);
      ImGui::SetNextItemWidth(170.0f);
      const std::string label = static_cast<std::size_t>(i) < names.size() ? names[static_cast<std::size_t>(i)]
                                                                            : "layer " + std::to_string(i);
      if (ImGui::SliderFloat(label.c_str(), &w, 0.0f, 1.0f)) layers->set_weight(i, w);
    }
  }
  ImGui::End();
}

void scene_panel(App& app, const ImGuiIO& io) {
  ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - 10.0f, 10.0f), ImGuiCond_Always, ImVec2(1.0f, 0.0f));
  ImGui::SetNextWindowSize(ImVec2(360.0f, 0.0f), ImGuiCond_Always);
  const std::string title = std::string("Scene: ") + demo::kSceneNames[app.scene_index] + "###scene";
  ImGui::Begin(title.c_str(), nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize);
  app.scene->ui();
  ImGui::End();
}

bool save_back_buffer(const std::string& path, int width, int height) {
  std::vector<std::uint8_t> pixels(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3);
  glFinish();
  glReadBuffer(GL_BACK);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
  return demo::write_png(path, width, height, pixels, true);
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  if (!parse_args(argc, argv, opt)) return 2;
  const bool capture = !opt.capture.empty();
  if (capture && opt.frames <= 0) opt.frames = 120;
  int scene_index = -1;
  for (int i = 0; i < 4; ++i) {
    if (opt.scene == demo::kSceneNames[i]) scene_index = i;
  }
  if (scene_index < 0) {
    std::fprintf(stderr, "fd_demo: unknown scene '%s'\n", opt.scene.c_str());
    usage();
    return 2;
  }

  glfwSetErrorCallback([](int code, const char* text) { std::fprintf(stderr, "GLFW error %d: %s\n", code, text); });
  if (!glfwInit()) return 1;
  glfwWindowHint(GLFW_SAMPLES, 4);
  if (capture && !opt.visible) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
  GLFWwindow* window = glfwCreateWindow(kWindowWidth, kWindowHeight, "FluidDynamics - visual debugger", nullptr, nullptr);
  if (!window) {
    glfwTerminate();
    return 1;
  }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(capture ? 0 : 1);

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.IniFilename = nullptr;  // fixed layout, nothing written next to the executable
  style_imgui();
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL2_Init();

  App app;
  app.set_scene(scene_index);
  for (const auto& [key, value] : opt.settings) {
    if (!app.scene->set_option(key, value)) {
      std::fprintf(stderr, "fd_demo: scene '%s' ignored option %s=%s\n", opt.scene.c_str(), key.c_str(), value.c_str());
    }
  }
  for (const auto& [name, on] : opt.toggles) {
    if (bool* t = find_toggle(app.toggles, name)) {
      *t = on;
    } else {
      std::fprintf(stderr, "fd_demo: unknown display toggle '%s'\n", name.c_str());
    }
  }
  if (opt.camera) {
    app.camera.yaw = fd::deg_to_rad(opt.cam_yaw);
    app.camera.pitch = fd::deg_to_rad(opt.cam_pitch);
    app.camera.distance = opt.cam_distance;
  }

  int exit_code = 0;
  double last_time = glfwGetTime();
  while (!glfwWindowShouldClose(window)) {
    glfwPollEvents();
    ImGui_ImplOpenGL2_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    const double now = glfwGetTime();
    const auto real_dt = static_cast<float>(now - last_time);
    last_time = now;

    float dt = 0.0f;
    if (capture) {
      dt = kFixedStep;
    } else if (!app.paused) {
      dt = std::min(real_dt, 1.0f / 20.0f) * app.time_scale;
    } else if (app.step_once) {
      dt = kFixedStep * app.time_scale;
      app.step_once = false;
    }
    if (capture && app.frame == opt.hit_at_frame) app.scene->scripted_event();
    const demo::FrameInput input = capture ? demo::FrameInput{} : read_input(window, app.camera, io);
    if (dt > 0.0f) {
      app.scene->step(dt, input);
      ++app.frame;
    }
    if (!capture) handle_camera_mouse(app.camera, io);
    app.camera.target = app.scene->focus();

    int fb_width = 0, fb_height = 0;
    glfwGetFramebufferSize(window, &fb_width, &fb_height);
    const auto draw_start = demo::Clock::now();
    demo::View view;
    demo::gfx::begin_frame(app.camera, fb_width, fb_height, view);
    view.width = io.DisplaySize.x;  // labels are placed in ImGui (window) coordinates
    view.height = io.DisplaySize.y;
    app.scene->draw(app.toggles, view);
    const std::vector<demo::SkeletonView> skeletons = app.scene->skeletons();
    if (app.toggles.skeleton) {
      demo::gfx::begin_overlay();
      for (const demo::SkeletonView& sv : skeletons) demo::draw_skeleton(*sv.skeleton, sv.model, sv.world);
      demo::gfx::end_overlay();
    }
    demo::gfx::end_frame();
    app.scene->timings.draw_ms = demo::ms_since(draw_start);
    if (dt > 0.0f) app.record_timings();

    if (!capture && !io.WantCaptureMouse) {
      for (const demo::SkeletonView& sv : skeletons) {
        if (demo::hover_bone_name(*sv.skeleton, sv.model, sv.world, view, io.MousePos.x, io.MousePos.y)) break;
      }
    }
    debug_panel(app, io);
    scene_panel(app, io);
    ImGui::Render();
    ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

    if (capture && app.frame >= opt.frames) {
      if (save_back_buffer(opt.capture, fb_width, fb_height)) {
        std::printf("fd_demo: wrote %s (%dx%d, scene %s, %ld frames)\n", opt.capture.c_str(), fb_width, fb_height,
                    opt.scene.c_str(), app.frame);
        const std::string stats = app.scene->stats();
        if (!stats.empty()) std::printf("fd_demo: %s\n", stats.c_str());
      } else {
        std::fprintf(stderr, "fd_demo: could not write %s\n", opt.capture.c_str());
        exit_code = 1;
      }
      break;
    }
    glfwSwapBuffers(window);
  }

  app.scene.reset();  // releases display lists while the context is current
  ImGui_ImplOpenGL2_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();
  glfwDestroyWindow(window);
  glfwTerminate();
  return exit_code;
}
