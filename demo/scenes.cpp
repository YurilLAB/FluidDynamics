#include "scenes.hpp"

#include <algorithm>
#include <cstdio>

namespace demo {

using fd::Vec3;

std::unique_ptr<Scene> make_scene(std::string_view name) {
  if (name == "locomotion") return make_locomotion_scene();
  if (name == "ik") return make_ik_scene();
  if (name == "physics") return make_physics_scene();
  if (name == "creature") return make_creature_scene();
  return nullptr;
}

bool check(const fd::Status& s, const char* what) {
  if (!s.is_ok()) std::fprintf(stderr, "fd_demo: %s failed: %s\n", what, s.to_string().c_str());
  return s.is_ok();
}

// ---------------------------------------------------------------------------------------------
void Terrain::set(TerrainKind kind, float bump_amplitude) {
  using fd::proc::HeightfieldGround;
  kind_ = kind;
  switch (kind) {
    case TerrainKind::Flat: field_.reset(); break;
    case TerrainKind::Stairs:
      field_ = std::make_unique<HeightfieldGround>(HeightfieldGround::stairs(0.15f, 0.3f, 8));
      break;
    case TerrainKind::Slope:
      field_ = std::make_unique<HeightfieldGround>(HeightfieldGround::slope(fd::deg_to_rad(12.0f)));
      break;
    case TerrainKind::Bumps:
      field_ = std::make_unique<HeightfieldGround>(HeightfieldGround::bumps(bump_amplitude, 2.5f, 7));
      break;
  }
  if (field_) {
    x0_ = field_->origin_x();
    z0_ = field_->origin_z();
    x1_ = x0_ + static_cast<float>(field_->cells_x()) * field_->cell_size();
    z1_ = z0_ + static_cast<float>(field_->cells_z()) * field_->cell_size();
    const fd::proc::HeightfieldGround* f = field_.get();
    mesh_.build([f](float x, float z) { return f->height(x, z); }, x0_, z0_, x1_, z1_, f->cell_size());
  } else {
    x0_ = z0_ = -8.0f;
    x1_ = z1_ = 8.0f;
    mesh_.build([](float, float) { return 0.0f; }, x0_, z0_, x1_, z1_, 0.5f);
  }
}

const fd::proc::GroundQuery* Terrain::query() const {
  if (field_) return field_.get();
  return &plane_;
}

float Terrain::height(float x, float z) const { return field_ ? field_->height(x, z) : 0.0f; }

Vec3 Terrain::clamp_inside(Vec3 p, float margin) const {
  p.x = std::clamp(p.x, x0_ + margin, x1_ - margin);
  p.z = std::clamp(p.z, z0_ + margin, z1_ - margin);
  return p;
}

// ---------------------------------------------------------------------------------------------
void draw_foot_debug(const fd::proc::FootPlacement& feet) {
  const Vec3 up = Vec3::unit_y();
  for (const fd::proc::LegDebug& leg : feet.debug()) {
    const Vec3 origin = leg.animated_ankle + up * feet.settings.ray_start;
    const Vec3 end = leg.hit ? leg.hit_point : origin - up * feet.settings.ray_length;
    gfx::line(origin, end, palette::kRay, 1.5f);
    gfx::dot(leg.animated_ankle, 0.014f, {0.75f, 0.75f, 0.75f});
    gfx::dot(leg.target_ankle, 0.02f, palette::kTarget);
    if (leg.hit) {
      const Color c = mix({0.9f, 0.9f, 0.4f}, palette::kHit, leg.plant);
      gfx::cross(leg.hit_point, 0.05f, c, 2.5f);
      gfx::line(leg.hit_point, leg.hit_point + leg.hit_normal * 0.2f, c, 2.0f);
    }
  }
}

void draw_com_and_support(Vec3 com, std::span<const fd::proc::Vec2> hull, const Terrain& terrain) {
  const float ground = terrain.height(com.x, com.z);
  std::vector<Vec3> poly;
  poly.reserve(hull.size());
  for (const fd::proc::Vec2& p : hull) poly.push_back({p.x, terrain.height(p.x, p.z) + 0.012f, p.z});
  gfx::polyline(poly, palette::kSupport, true, 2.5f);
  gfx::line(com, {com.x, ground, com.z}, palette::kCom, 1.5f);
  gfx::cross({com.x, ground + 0.012f, com.z}, 0.05f, palette::kCom, 2.5f);
  gfx::dot(com, 0.035f, palette::kCom);
}

}  // namespace demo
