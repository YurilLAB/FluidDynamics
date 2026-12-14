#pragma once
// The only thing procedural movement needs from a game's collision world: ray casts.
// Games implement GroundQuery over their physics engine; tests and the demo use the
// self-contained plane and heightfield versions here.

#include <optional>
#include <vector>

#include "fd/core/math.hpp"

namespace fd::proc {

struct GroundHit {
  Vec3 point;
  Vec3 normal;  // unit, world space
  float distance = 0.0f;
};

class GroundQuery {
 public:
  virtual ~GroundQuery() = default;
  /// `direction` must be unit length. Returns the first hit within `max_distance`.
  virtual std::optional<GroundHit> raycast(Vec3 origin, Vec3 direction, float max_distance) const = 0;
};

class PlaneGround final : public GroundQuery {
 public:
  PlaneGround(Vec3 point = Vec3::zero(), Vec3 normal = Vec3::unit_y()) : point_(point), normal_(normalize(normal)) {}
  std::optional<GroundHit> raycast(Vec3 origin, Vec3 direction, float max_distance) const override;

 private:
  Vec3 point_, normal_;
};

/// Regular grid of heights over XZ with bilinear interpolation. Outside the grid the edge
/// heights extend outwards.
class HeightfieldGround final : public GroundQuery {
 public:
  HeightfieldGround(float origin_x, float origin_z, float cell_size, int cells_x, int cells_z);
  float& at(int ix, int iz) { return heights_[static_cast<std::size_t>(iz * (nx_ + 1) + ix)]; }
  float height(float x, float z) const;
  Vec3 normal(float x, float z) const;
  std::optional<GroundHit> raycast(Vec3 origin, Vec3 direction, float max_distance) const override;

  int cells_x() const { return nx_; }
  int cells_z() const { return nz_; }
  float cell_size() const { return cell_; }
  float origin_x() const { return ox_; }
  float origin_z() const { return oz_; }

  /// Test/demo terrains.
  static HeightfieldGround stairs(float step_height, float step_depth, int steps);
  static HeightfieldGround slope(float angle_radians);
  static HeightfieldGround bumps(float amplitude, float wavelength, unsigned seed);

 private:
  float sample(int ix, int iz) const;
  float ox_, oz_, cell_;
  int nx_, nz_;
  std::vector<float> heights_;
};

}  // namespace fd::proc
