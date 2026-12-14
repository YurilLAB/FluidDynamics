#pragma once
// Immediate-mode drawing for the debugger: orbit camera, lit primitives, debug lines, a
// heightfield ground mesh and a capsule "mannequin" built from any skeleton.

#include <functional>
#include <span>
#include <string_view>
#include <vector>

#include "fd/core/math.hpp"
#include "fd/skeleton/skeleton.hpp"

namespace demo {

struct Color {
  float r = 1.0f, g = 1.0f, b = 1.0f, a = 1.0f;
  constexpr Color() = default;
  constexpr Color(float red, float green, float blue, float alpha = 1.0f) : r(red), g(green), b(blue), a(alpha) {}
};
Color mix(Color a, Color b, float t);

namespace palette {
inline constexpr Color kBone{1.0f, 0.86f, 0.25f};
inline constexpr Color kJoint{1.0f, 1.0f, 1.0f};
inline constexpr Color kTarget{0.95f, 0.22f, 0.2f};
inline constexpr Color kPole{0.2f, 0.85f, 0.95f};
inline constexpr Color kRay{1.0f, 0.9f, 0.3f};
inline constexpr Color kHit{0.3f, 1.0f, 0.4f};
inline constexpr Color kCom{1.0f, 0.3f, 0.9f};
inline constexpr Color kSupport{0.3f, 0.95f, 0.85f};
inline constexpr Color kTrajectory{0.35f, 0.65f, 1.0f};
inline constexpr Color kAim{1.0f, 0.55f, 0.1f};
inline constexpr Color kGunMetal{0.2f, 0.21f, 0.23f};
inline constexpr Color kFurniture{0.36f, 0.3f, 0.24f};
}  // namespace palette

struct OrbitCamera {
  fd::Vec3 target{0.0f, 1.0f, 0.0f};  // followed point (set by the scene)
  fd::Vec3 pan;                       // user offset from the followed point
  float yaw = 0.6f;                   // radians about +Y; 0 looks from +Z towards -Z
  float pitch = 0.3f;                 // radians above the horizon
  float distance = 5.0f;
  float fov_y = fd::deg_to_rad(45.0f);

  fd::Vec3 focus() const { return target + pan; }
  fd::Vec3 eye() const;
  fd::Mat4 view() const;
  fd::Mat4 projection(float aspect) const;
  fd::Vec3 forward_flat() const;
  fd::Vec3 right_flat() const;
};

/// The current frame's camera, for projecting labels and picking.
struct View {
  fd::Mat4 view, proj;
  float width = 1.0f, height = 1.0f;
  /// World point to window pixels (top-left origin). False when behind the camera.
  bool to_screen(fd::Vec3 p, float& x, float& y) const;
  /// Text over the 3D view at a world point (drawn by ImGui behind its windows).
  void label(fd::Vec3 p, std::string_view text, Color c = {1, 1, 1, 1}) const;
};

namespace gfx {
void begin_frame(const OrbitCamera& cam, int width, int height, View& view);
void end_frame();
/// Overlays ignore depth so debug markers stay visible through the body.
void begin_overlay();
void end_overlay();

void line(fd::Vec3 a, fd::Vec3 b, Color c, float width = 2.0f);
void polyline(std::span<const fd::Vec3> points, Color c, bool closed, float width = 2.0f);
void dot(fd::Vec3 p, float radius, Color c);       // unlit sphere: reads as a round marker
void cross(fd::Vec3 p, float size, Color c, float width = 2.0f);
void arrow(fd::Vec3 from, fd::Vec3 to, Color c, float width = 3.0f);
void triad(const fd::Transform& t, float size, float width = 2.5f);
void circle(fd::Vec3 center, fd::Vec3 normal, float radius, Color c, float width = 2.0f);

void sphere(fd::Vec3 center, float radius, Color c);
void capsule(fd::Vec3 a, fd::Vec3 b, float radius, Color c);
/// Lit box centred on `frame`'s origin, axes along the frame.
void box(const fd::Transform& frame, fd::Vec3 half_extents, Color c);
}  // namespace gfx

/// Checker-tiled ground compiled once into a display list.
class GroundMesh {
 public:
  using HeightFn = std::function<float(float, float)>;
  GroundMesh() = default;
  GroundMesh(const GroundMesh&) = delete;
  GroundMesh& operator=(const GroundMesh&) = delete;
  ~GroundMesh();

  void build(const HeightFn& height, float x0, float z0, float x1, float z1, float cell);
  void draw() const;

 private:
  unsigned list_ = 0;
};

/// Shaded capsule figure derived from bone names (humanoid and quadruped rigs), with left/right
/// tints so the facing reads at a glance.
class Mannequin {
 public:
  explicit Mannequin(const fd::Skeleton& skeleton);
  /// `heat` (optional, one per bone, 0..1) tints segments towards red, e.g. physics weight.
  void draw(std::span<const fd::Transform> model, const fd::Transform& world, std::span<const float> heat = {}) const;

 private:
  struct Segment {
    fd::BoneIndex parent, child;
    float radius;
    Color color;
    bool head;
  };
  std::vector<Segment> segments_;
  fd::BoneIndex head_ = fd::kInvalidBone;
  fd::Vec3 head_forward_local_;
};

void draw_skeleton(const fd::Skeleton& s, std::span<const fd::Transform> model, const fd::Transform& world);
/// Shows the name of the joint nearest the mouse (within a few pixels). Returns true if one was shown.
bool hover_bone_name(const fd::Skeleton& s, std::span<const fd::Transform> model, const fd::Transform& world,
                     const View& view, float mouse_x, float mouse_y);

}  // namespace demo
