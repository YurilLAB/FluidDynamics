#include "draw.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

#ifndef GL_MULTISAMPLE
#define GL_MULTISAMPLE 0x809D
#endif

namespace demo {

using fd::Quat;
using fd::Transform;
using fd::Vec3;

Color mix(Color a, Color b, float t) {
  return {fd::lerp(a.r, b.r, t), fd::lerp(a.g, b.g, t), fd::lerp(a.b, b.b, t), fd::lerp(a.a, b.a, t)};
}

namespace {

constexpr Color kSkyTop{0.13f, 0.15f, 0.19f};
constexpr Color kHorizon{0.46f, 0.5f, 0.55f};

void gl_color(Color c) { glColor4f(c.r, c.g, c.b, c.a); }
void gl_vertex(Vec3 p) { glVertex3f(p.x, p.y, p.z); }
void gl_normal(Vec3 n) { glNormal3f(n.x, n.y, n.z); }

struct Vec4 {
  float x, y, z, w;
};
Vec4 mul(const fd::Mat4& m, Vec3 p) {
  const auto row = [&](int r) { return m.m[0][r] * p.x + m.m[1][r] * p.y + m.m[2][r] * p.z + m.m[3][r]; };
  return {row(0), row(1), row(2), row(3)};
}

// Unit sphere shared by spheres, capsules and dots.
constexpr int kSlices = 18;
constexpr int kStacks = 10;
struct SphereTable {
  std::array<Vec3, (kStacks + 1) * (kSlices + 1)> n;
  SphereTable() {
    for (int i = 0; i <= kStacks; ++i) {
      const float phi = fd::kPi * static_cast<float>(i) / static_cast<float>(kStacks);
      for (int j = 0; j <= kSlices; ++j) {
        const float theta = fd::kTwoPi * static_cast<float>(j) / static_cast<float>(kSlices);
        n[static_cast<std::size_t>(i * (kSlices + 1) + j)] =
            Vec3{std::sin(phi) * std::cos(theta), std::cos(phi), std::sin(phi) * std::sin(theta)};
      }
    }
  }
  Vec3 at(int i, int j) const { return n[static_cast<std::size_t>(i * (kSlices + 1) + j)]; }
};
const SphereTable& sphere_table() {
  static const SphereTable table;
  return table;
}

void sphere_geometry(Vec3 c, float r, bool with_normals) {
  const SphereTable& t = sphere_table();
  for (int i = 0; i < kStacks; ++i) {
    glBegin(GL_QUAD_STRIP);
    for (int j = 0; j <= kSlices; ++j) {
      for (int k = 0; k < 2; ++k) {
        const Vec3 n = t.at(i + k, j);
        if (with_normals) gl_normal(n);
        gl_vertex(c + n * r);
      }
    }
    glEnd();
  }
}

std::string_view strip_side(std::string_view name) {
  if (name.size() > 2 && (name.ends_with("_l") || name.ends_with("_r"))) name.remove_suffix(2);
  return name;
}

bool has(std::string_view s, std::string_view key) { return s.find(key) != std::string_view::npos; }

/// Radius of the segment parent -> child, from the built-in rigs' naming. 0 = not drawn.
float segment_radius(std::string_view parent_name, std::string_view child_name) {
  const std::string_view p = strip_side(parent_name);
  const std::string_view c = strip_side(child_name);
  if (p == "root") return 0.0f;
  if (has(c, "thumb") || has(c, "index") || has(c, "middle")) return p == "hand" ? 0.024f : 0.0115f;
  struct Rule {
    std::string_view parent, child;  // empty child = any
    float radius;
  };
  static constexpr Rule kRules[] = {
      // humanoid
      {"pelvis", "spine_01", 0.115f}, {"pelvis", "thigh", 0.085f}, {"spine_01", "", 0.12f},
      {"spine_02", "", 0.13f}, {"spine_03", "neck", 0.115f}, {"spine_03", "clavicle", 0.065f},
      {"neck", "", 0.05f}, {"clavicle", "", 0.055f}, {"upperarm", "", 0.05f}, {"lowerarm", "", 0.04f},
      {"hand", "", 0.03f}, {"thigh", "", 0.075f}, {"calf", "", 0.055f}, {"foot", "", 0.045f},
      {"ball", "", 0.035f},
      // quadruped (its spine shares the humanoid names above)
      {"pelvis", "tail_01", 0.05f}, {"pelvis", "hind_upper", 0.09f},
      {"chest", "neck", 0.11f}, {"chest", "front_upper", 0.085f}, {"head", "head_end", 0.075f},
      {"tail_01", "", 0.04f}, {"tail_02", "", 0.03f}, {"tail_03", "", 0.022f},
      {"front_upper", "", 0.06f}, {"front_lower", "", 0.045f}, {"front_wrist", "", 0.035f},
      {"hind_upper", "", 0.07f}, {"hind_lower", "", 0.05f}, {"hind_hock", "", 0.035f},
  };
  for (const Rule& r : kRules) {
    if (r.parent == p && (r.child.empty() || r.child == c)) return r.radius;
  }
  return 0.035f;
}

}  // namespace

// ---------------------------------------------------------------------------------------------
Vec3 OrbitCamera::eye() const {
  const float cp = std::cos(pitch);
  return focus() + Vec3{cp * std::sin(yaw), std::sin(pitch), cp * std::cos(yaw)} * distance;
}
fd::Mat4 OrbitCamera::view() const { return fd::look_at(eye(), focus(), Vec3::unit_y()); }
fd::Mat4 OrbitCamera::projection(float aspect) const { return fd::perspective(fov_y, aspect, 0.05f, 200.0f); }
Vec3 OrbitCamera::forward_flat() const {
  Vec3 f = focus() - eye();
  f.y = 0.0f;
  return fd::normalize(f, -Vec3::unit_z());
}
Vec3 OrbitCamera::right_flat() const { return fd::normalize(fd::cross(forward_flat(), Vec3::unit_y()), Vec3::unit_x()); }

bool View::to_screen(Vec3 p, float& x, float& y) const {
  const Vec4 v = mul(view, p);
  const Vec4 c = mul(proj, Vec3{v.x, v.y, v.z});
  if (c.w <= 1e-4f) return false;
  x = (c.x / c.w * 0.5f + 0.5f) * width;
  y = (1.0f - (c.y / c.w * 0.5f + 0.5f)) * height;
  return true;
}

void View::label(Vec3 p, std::string_view text, Color c) const {
  float x = 0.0f, y = 0.0f;
  if (!to_screen(p, x, y)) return;
  ImDrawList* dl = ImGui::GetBackgroundDrawList();
  const ImVec2 size = ImGui::CalcTextSize(text.data(), text.data() + text.size());
  const ImVec2 at(x - size.x * 0.5f, y - size.y * 0.5f);
  dl->AddRectFilled(ImVec2(at.x - 4, at.y - 2), ImVec2(at.x + size.x + 4, at.y + size.y + 2), IM_COL32(0, 0, 0, 150), 3.0f);
  dl->AddText(at, ImGui::ColorConvertFloat4ToU32(ImVec4(c.r, c.g, c.b, c.a)), text.data(), text.data() + text.size());
}

// ---------------------------------------------------------------------------------------------
namespace gfx {

void begin_frame(const OrbitCamera& cam, int width, int height, View& view) {
  glViewport(0, 0, width, height);
  glClearColor(kHorizon.r, kHorizon.g, kHorizon.b, 1.0f);
  glClearDepth(1.0);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  // Sky gradient.
  glDisable(GL_DEPTH_TEST);
  glDisable(GL_LIGHTING);
  glDisable(GL_FOG);
  glMatrixMode(GL_PROJECTION);
  glLoadIdentity();
  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();
  glBegin(GL_QUADS);
  gl_color(kHorizon);
  glVertex2f(-1.0f, -1.0f);
  glVertex2f(1.0f, -1.0f);
  gl_color(kSkyTop);
  glVertex2f(1.0f, 1.0f);
  glVertex2f(-1.0f, 1.0f);
  glEnd();

  view.width = static_cast<float>(width);
  view.height = static_cast<float>(height);
  view.view = cam.view();
  view.proj = cam.projection(view.width / std::max(1.0f, view.height));
  glMatrixMode(GL_PROJECTION);
  glLoadMatrixf(view.proj.data());
  glMatrixMode(GL_MODELVIEW);
  glLoadMatrixf(view.view.data());

  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LEQUAL);
  glEnable(GL_MULTISAMPLE);
  glShadeModel(GL_SMOOTH);
  glEnable(GL_NORMALIZE);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  // Key light from above-front-left, cool fill from behind; positions are in world space.
  const float key_pos[4] = {0.45f, 1.0f, 0.55f, 0.0f};
  const float key_col[4] = {0.78f, 0.76f, 0.7f, 1.0f};
  const float fill_pos[4] = {-0.6f, 0.35f, -0.7f, 0.0f};
  const float fill_col[4] = {0.24f, 0.27f, 0.34f, 1.0f};
  const float ambient[4] = {0.3f, 0.31f, 0.34f, 1.0f};
  const float black[4] = {0.0f, 0.0f, 0.0f, 1.0f};
  glLightfv(GL_LIGHT0, GL_POSITION, key_pos);
  glLightfv(GL_LIGHT0, GL_DIFFUSE, key_col);
  glLightfv(GL_LIGHT0, GL_SPECULAR, black);
  glLightfv(GL_LIGHT1, GL_POSITION, fill_pos);
  glLightfv(GL_LIGHT1, GL_DIFFUSE, fill_col);
  glLightfv(GL_LIGHT1, GL_SPECULAR, black);
  glLightModelfv(GL_LIGHT_MODEL_AMBIENT, ambient);
  glEnable(GL_LIGHT0);
  glEnable(GL_LIGHT1);
  glEnable(GL_COLOR_MATERIAL);
  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

  const float fog_col[4] = {kHorizon.r, kHorizon.g, kHorizon.b, 1.0f};
  glFogi(GL_FOG_MODE, GL_LINEAR);
  glFogf(GL_FOG_START, 14.0f);
  glFogf(GL_FOG_END, 42.0f);
  glFogfv(GL_FOG_COLOR, fog_col);
  glEnable(GL_FOG);
}

void end_frame() {
  glDisable(GL_LIGHTING);
  glDisable(GL_FOG);
  glDisable(GL_DEPTH_TEST);
  glLineWidth(1.0f);
}

void begin_overlay() { glDisable(GL_DEPTH_TEST); }
void end_overlay() { glEnable(GL_DEPTH_TEST); }

void line(Vec3 a, Vec3 b, Color c, float width) {
  glDisable(GL_LIGHTING);
  glLineWidth(width);
  gl_color(c);
  glBegin(GL_LINES);
  gl_vertex(a);
  gl_vertex(b);
  glEnd();
}

void polyline(std::span<const Vec3> points, Color c, bool closed, float width) {
  if (points.size() < 2) return;
  glDisable(GL_LIGHTING);
  glLineWidth(width);
  gl_color(c);
  glBegin(closed ? GL_LINE_LOOP : GL_LINE_STRIP);
  for (const Vec3& p : points) gl_vertex(p);
  glEnd();
}

void dot(Vec3 p, float radius, Color c) {
  glDisable(GL_LIGHTING);
  gl_color(c);
  sphere_geometry(p, radius, false);
}

void cross(Vec3 p, float size, Color c, float width) {
  glDisable(GL_LIGHTING);
  glLineWidth(width);
  gl_color(c);
  glBegin(GL_LINES);
  for (const Vec3 axis : {Vec3::unit_x(), Vec3::unit_y(), Vec3::unit_z()}) {
    gl_vertex(p - axis * size);
    gl_vertex(p + axis * size);
  }
  glEnd();
}

void arrow(Vec3 from, Vec3 to, Color c, float width) {
  const Vec3 d = to - from;
  const float len = fd::length(d);
  if (len < 1e-5f) return;
  const Vec3 dir = d / len;
  const Vec3 side = fd::any_orthogonal(dir);
  const Vec3 side2 = fd::cross(dir, side);
  const float head = std::min(0.12f, len * 0.35f);
  line(from, to, c, width);
  glBegin(GL_LINES);
  for (const Vec3 s : {side, -side, side2, -side2}) {
    gl_vertex(to);
    gl_vertex(to - dir * head + s * head * 0.45f);
  }
  glEnd();
}

void triad(const Transform& t, float size, float width) {
  line(t.translation, t.translation + fd::rotate(t.rotation, Vec3::unit_x()) * size, {0.95f, 0.25f, 0.25f}, width);
  line(t.translation, t.translation + fd::rotate(t.rotation, Vec3::unit_y()) * size, {0.3f, 0.95f, 0.3f}, width);
  line(t.translation, t.translation + fd::rotate(t.rotation, Vec3::unit_z()) * size, {0.3f, 0.5f, 1.0f}, width);
}

void circle(Vec3 center, Vec3 normal, float radius, Color c, float width) {
  const Vec3 n = fd::normalize(normal);
  const Vec3 u = fd::any_orthogonal(n);
  const Vec3 v = fd::cross(n, u);
  glDisable(GL_LIGHTING);
  glLineWidth(width);
  gl_color(c);
  glBegin(GL_LINE_LOOP);
  for (int i = 0; i < 40; ++i) {
    const float a = fd::kTwoPi * static_cast<float>(i) / 40.0f;
    gl_vertex(center + (u * std::cos(a) + v * std::sin(a)) * radius);
  }
  glEnd();
}

void sphere(Vec3 center, float radius, Color c) {
  glEnable(GL_LIGHTING);
  gl_color(c);
  sphere_geometry(center, radius, true);
}

void capsule(Vec3 a, Vec3 b, float radius, Color c) {
  glEnable(GL_LIGHTING);
  gl_color(c);
  const Vec3 d = b - a;
  const float len = fd::length(d);
  if (len > 1e-5f) {
    const Vec3 axis = d / len;
    const Vec3 u = fd::any_orthogonal(axis);
    const Vec3 v = fd::cross(axis, u);
    glBegin(GL_QUAD_STRIP);
    for (int i = 0; i <= kSlices; ++i) {
      const float t = fd::kTwoPi * static_cast<float>(i) / static_cast<float>(kSlices);
      const Vec3 n = u * std::cos(t) + v * std::sin(t);
      gl_normal(n);
      gl_vertex(a + n * radius);
      gl_vertex(b + n * radius);
    }
    glEnd();
  }
  sphere_geometry(a, radius, true);
  sphere_geometry(b, radius, true);
}

void box(const Transform& frame, Vec3 h, Color c) {
  glEnable(GL_LIGHTING);
  gl_color(c);
  const Vec3 ax = fd::rotate(frame.rotation, Vec3::unit_x());
  const Vec3 ay = fd::rotate(frame.rotation, Vec3::unit_y());
  const Vec3 az = fd::rotate(frame.rotation, Vec3::unit_z());
  const Vec3 o = frame.translation;
  struct Face {
    Vec3 n, u, v;
    float hn, hu, hv;
  };
  const Face faces[6] = {{ax, ay, az, h.x, h.y, h.z},  {-ax, az, ay, h.x, h.z, h.y}, {ay, az, ax, h.y, h.z, h.x},
                         {-ay, ax, az, h.y, h.x, h.z}, {az, ax, ay, h.z, h.x, h.y},  {-az, ay, ax, h.z, h.y, h.x}};
  glBegin(GL_QUADS);
  for (const Face& f : faces) {
    const Vec3 center = o + f.n * f.hn;
    gl_normal(f.n);
    gl_vertex(center - f.u * f.hu - f.v * f.hv);
    gl_vertex(center + f.u * f.hu - f.v * f.hv);
    gl_vertex(center + f.u * f.hu + f.v * f.hv);
    gl_vertex(center - f.u * f.hu + f.v * f.hv);
  }
  glEnd();
}

}  // namespace gfx

// ---------------------------------------------------------------------------------------------
GroundMesh::~GroundMesh() {
  if (list_ != 0) glDeleteLists(list_, 1);
}

void GroundMesh::build(const HeightFn& height, float x0, float z0, float x1, float z1, float cell) {
  if (list_ != 0) glDeleteLists(list_, 1);
  list_ = glGenLists(1);
  const int nx = std::max(1, static_cast<int>(std::lround((x1 - x0) / cell)));
  const int nz = std::max(1, static_cast<int>(std::lround((z1 - z0) / cell)));
  const auto idx = [&](int ix, int iz) { return static_cast<std::size_t>(iz * (nx + 1) + ix); };
  std::vector<float> h(static_cast<std::size_t>((nx + 1) * (nz + 1)));
  for (int iz = 0; iz <= nz; ++iz) {
    for (int ix = 0; ix <= nx; ++ix) {
      h[idx(ix, iz)] = height(x0 + static_cast<float>(ix) * cell, z0 + static_cast<float>(iz) * cell);
    }
  }
  const auto hv = [&](int ix, int iz) { return h[idx(std::clamp(ix, 0, nx), std::clamp(iz, 0, nz))]; };
  const auto normal = [&](int ix, int iz) {
    const float dx = (hv(ix + 1, iz) - hv(ix - 1, iz)) / (2.0f * cell);
    const float dz = (hv(ix, iz + 1) - hv(ix, iz - 1)) / (2.0f * cell);
    return fd::normalize(Vec3{-dx, 1.0f, -dz});
  };
  const auto vertex = [&](int ix, int iz) {
    gl_normal(normal(ix, iz));
    glVertex3f(x0 + static_cast<float>(ix) * cell, hv(ix, iz), z0 + static_cast<float>(iz) * cell);
  };

  constexpr float kTile = 0.5f;
  constexpr Color kLight{0.64f, 0.65f, 0.63f};
  constexpr Color kDark{0.54f, 0.56f, 0.55f};
  constexpr Color kRiser{0.33f, 0.34f, 0.37f};
  glNewList(list_, GL_COMPILE);
  glBegin(GL_QUADS);
  for (int iz = 0; iz < nz; ++iz) {
    for (int ix = 0; ix < nx; ++ix) {
      const float cx = x0 + (static_cast<float>(ix) + 0.5f) * cell;
      const float cz = z0 + (static_cast<float>(iz) + 0.5f) * cell;
      const int tile = static_cast<int>(std::floor(cx / kTile)) + static_cast<int>(std::floor(cz / kTile));
      // Steep quads (stair risers, cliff edges) are darkened so height changes read clearly.
      const float rise = std::max({std::abs(hv(ix + 1, iz) - hv(ix, iz)), std::abs(hv(ix, iz + 1) - hv(ix, iz)),
                                   std::abs(hv(ix + 1, iz + 1) - hv(ix, iz))});
      const float steep = fd::smoothstep((rise / cell - 0.8f) / 1.5f);
      gl_color(mix((tile & 1) ? kLight : kDark, kRiser, steep));
      vertex(ix, iz);
      vertex(ix, iz + 1);
      vertex(ix + 1, iz + 1);
      vertex(ix + 1, iz);
    }
  }
  glEnd();
  glEndList();
}

void GroundMesh::draw() const {
  if (list_ == 0) return;
  glEnable(GL_LIGHTING);
  glEnable(GL_POLYGON_OFFSET_FILL);
  glPolygonOffset(1.0f, 1.0f);
  glCallList(list_);
  glDisable(GL_POLYGON_OFFSET_FILL);
}

// ---------------------------------------------------------------------------------------------
Mannequin::Mannequin(const fd::Skeleton& s) {
  constexpr Color kTorso{0.8f, 0.78f, 0.74f};
  constexpr Color kLeft{0.88f, 0.66f, 0.46f};
  constexpr Color kRight{0.52f, 0.66f, 0.86f};
  const auto bind = s.bind_model();
  const bool quadruped = s.find("chest") != fd::kInvalidBone;
  for (fd::BoneIndex c = 0; c < static_cast<fd::BoneIndex>(s.bone_count()); ++c) {
    const fd::BoneIndex p = s.parent(c);
    if (p == fd::kInvalidBone) continue;
    const std::string& pn = s.name(p);
    const std::string& cn = s.name(c);
    // A near-vertical head -> head_end segment is a humanoid head: drawn as a sphere.
    const Vec3 seg = bind[static_cast<std::size_t>(c)].translation - bind[static_cast<std::size_t>(p)].translation;
    const bool head = pn == "head" && cn == "head_end" && std::abs(seg.y) > 0.7f * fd::length(seg);
    float r = segment_radius(pn, cn);
    if (r <= 0.0f) continue;
    // Quadrupeds share the spine names with the humanoid but carry a heavier trunk and neck.
    const bool trunk = pn == "spine_01" || pn == "spine_02" || pn == "neck" || (pn == "pelvis" && cn == "spine_01") ||
                       (pn == "chest" && cn == "neck");
    if (quadruped && trunk) r *= 1.35f;
    const Color color = pn.ends_with("_l") ? kLeft : (pn.ends_with("_r") ? kRight : kTorso);
    segments_.push_back({p, c, r, color, head});
    if (head) {
      head_ = p;
      head_forward_local_ = fd::rotate(fd::conjugate(bind[static_cast<std::size_t>(p)].rotation), Vec3::unit_z());
    }
  }
}

void Mannequin::draw(std::span<const Transform> model, const Transform& world, std::span<const float> heat) const {
  constexpr Color kHot{0.95f, 0.28f, 0.2f};
  for (const Segment& s : segments_) {
    const Vec3 a = fd::transform_point(world, model[static_cast<std::size_t>(s.parent)].translation);
    const Vec3 b = fd::transform_point(world, model[static_cast<std::size_t>(s.child)].translation);
    Color c = s.color;
    if (!heat.empty()) c = mix(c, kHot, fd::saturate(heat[static_cast<std::size_t>(s.parent)]));
    if (!s.head) {
      gfx::capsule(a, b, s.radius, c);
      continue;
    }
    // Head: a sphere with a dark visor showing where the face points.
    const Vec3 center = (a + b) * 0.5f;
    const Quat rot = world.rotation * model[static_cast<std::size_t>(head_)].rotation;
    const Vec3 fwd = fd::rotate(rot, head_forward_local_);
    gfx::sphere(center, 0.105f, c);
    gfx::capsule(center + fwd * 0.07f + fd::normalize(fd::cross(fwd, b - a)) * 0.035f,
                 center + fwd * 0.07f - fd::normalize(fd::cross(fwd, b - a)) * 0.035f, 0.035f,
                 {0.15f, 0.16f, 0.2f});
  }
}

void draw_skeleton(const fd::Skeleton& s, std::span<const Transform> model, const Transform& world) {
  glDisable(GL_LIGHTING);
  glLineWidth(2.0f);
  gl_color(palette::kBone);
  glBegin(GL_LINES);
  for (fd::BoneIndex b = 0; b < static_cast<fd::BoneIndex>(s.bone_count()); ++b) {
    const fd::BoneIndex p = s.parent(b);
    if (p == fd::kInvalidBone) continue;
    gl_vertex(fd::transform_point(world, model[static_cast<std::size_t>(p)].translation));
    gl_vertex(fd::transform_point(world, model[static_cast<std::size_t>(b)].translation));
  }
  glEnd();
  for (std::size_t b = 0; b < s.bone_count(); ++b) {
    gfx::dot(fd::transform_point(world, model[b].translation), 0.012f, palette::kJoint);
  }
}

bool hover_bone_name(const fd::Skeleton& s, std::span<const Transform> model, const Transform& world, const View& view,
                     float mouse_x, float mouse_y) {
  int best = -1;
  float best_d2 = 9.0f * 9.0f;
  for (std::size_t b = 0; b < s.bone_count(); ++b) {
    float x = 0.0f, y = 0.0f;
    if (!view.to_screen(fd::transform_point(world, model[b].translation), x, y)) continue;
    const float d2 = (x - mouse_x) * (x - mouse_x) + (y - mouse_y) * (y - mouse_y);
    if (d2 < best_d2) {
      best_d2 = d2;
      best = static_cast<int>(b);
    }
  }
  if (best < 0) return false;
  const std::string& name = s.name(best);
  ImDrawList* dl = ImGui::GetForegroundDrawList();
  const ImVec2 at(mouse_x + 14.0f, mouse_y - 6.0f);
  const ImVec2 size = ImGui::CalcTextSize(name.c_str());
  dl->AddRectFilled(ImVec2(at.x - 4, at.y - 2), ImVec2(at.x + size.x + 4, at.y + size.y + 2), IM_COL32(20, 20, 24, 220), 3.0f);
  dl->AddText(at, IM_COL32(255, 220, 90, 255), name.c_str());
  return true;
}

}  // namespace demo
