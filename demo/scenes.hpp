#pragma once
// Demo scenes. Each scene owns its characters and systems, steps them with a given dt, draws
// itself and exposes its pipeline / layers so the common debug panel can inspect them.

#include <chrono>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "draw.hpp"
#include "fd/anim/layer_stack.hpp"
#include "fd/procedural/balance.hpp"
#include "fd/procedural/foot_placement.hpp"
#include "fd/procedural/ground.hpp"
#include "fd/skeleton/modifier.hpp"

namespace demo {

struct Toggles {
  bool skeleton = false;
  bool mannequin = true;
  bool ik_targets = true;
  bool sockets = true;
  bool attachments = true;
  bool ragdoll = true;
  bool balance = true;
  bool foot_rays = true;
  bool trajectory = true;
};

struct Timings {
  double anim_ms = 0.0, pipeline_ms = 0.0, attach_ms = 0.0, draw_ms = 0.0;
};

struct FrameInput {
  fd::Vec3 move;     // desired travel direction on XZ (length 0..1), already camera-relative
  bool run = false;
};

struct SkeletonView {
  const fd::Skeleton* skeleton = nullptr;
  std::span<const fd::Transform> model;
  fd::Transform world;
};

class Scene {
 public:
  virtual ~Scene() = default;
  virtual void step(float dt, const FrameInput& input) = 0;
  virtual void draw(const Toggles& toggles, const View& view) = 0;
  /// Scene-specific controls (drawn inside the scene panel).
  virtual void ui() = 0;
  virtual fd::Vec3 focus() const = 0;
  virtual void default_camera(OrbitCamera& cam) const = 0;
  virtual std::vector<SkeletonView> skeletons() const = 0;

  virtual fd::ModifierPipeline* pipeline() { return nullptr; }
  /// The pipeline's modifiers (the pipeline itself does not expose them).
  virtual std::vector<fd::PoseModifier*> modifiers() { return {}; }
  virtual fd::anim::LayerStack* layers() { return nullptr; }
  virtual std::vector<std::string> layer_names() const { return {}; }

  /// Scripted event for capture runs (e.g. the physics scene's chest hit).
  virtual void scripted_event() {}
  /// Command-line option such as ("terrain", "stairs"). Returns false when unknown.
  virtual bool set_option(std::string_view /*key*/, std::string_view /*value*/) { return false; }
  /// One-line summary printed after a capture run (worst errors seen, faults).
  virtual std::string stats() const { return {}; }

  Timings timings;
};

inline constexpr const char* kSceneNames[] = {"locomotion", "ik", "physics", "creature"};
std::unique_ptr<Scene> make_scene(std::string_view name);

std::unique_ptr<Scene> make_locomotion_scene();
std::unique_ptr<Scene> make_ik_scene();
std::unique_ptr<Scene> make_physics_scene();
std::unique_ptr<Scene> make_creature_scene();

// ---------------------------------------------------------------------------------------------
// Shared helpers.

using Clock = std::chrono::steady_clock;
inline double ms_since(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}
/// ImGui's printf-style calls take doubles; this keeps float promotion explicit.
inline double dbl(float v) { return static_cast<double>(v); }
/// Logs a failed set-up call to stderr. Returns s.is_ok().
bool check(const fd::Status& s, const char* what);

enum class TerrainKind { Flat, Stairs, Slope, Bumps };
inline constexpr const char* kTerrainNames[] = {"flat", "stairs", "slope", "bumps"};

/// Ground for a scene: the ray-cast query used by the systems plus its drawn mesh.
class Terrain {
 public:
  void set(TerrainKind kind, float bump_amplitude = 0.12f);
  TerrainKind kind() const { return kind_; }
  const fd::proc::GroundQuery* query() const;
  float height(float x, float z) const;
  /// Keeps a point inside the drawn area (minus a margin).
  fd::Vec3 clamp_inside(fd::Vec3 p, float margin) const;
  void draw() const { mesh_.draw(); }

 private:
  TerrainKind kind_ = TerrainKind::Flat;
  fd::proc::PlaneGround plane_;
  std::unique_ptr<fd::proc::HeightfieldGround> field_;
  float x0_ = -8.0f, z0_ = -8.0f, x1_ = 8.0f, z1_ = 8.0f;
  GroundMesh mesh_;
};

/// Rays, hits and targets of a FootPlacement modifier.
void draw_foot_debug(const fd::proc::FootPlacement& feet);
/// Centre of mass (with a drop line) and the support polygon laid on the terrain.
void draw_com_and_support(fd::Vec3 com, std::span<const fd::proc::Vec2> hull, const Terrain& terrain);

}  // namespace demo
