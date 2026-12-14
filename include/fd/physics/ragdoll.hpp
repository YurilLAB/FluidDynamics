#pragma once
// Particle ragdoll solved with XPBD (extended position-based dynamics).
//
// One particle per simulated joint, rigid distance constraints along bones, soft "bend"
// constraints to the grandparent (resist folding), and collisions against the ground and
// simple colliders. Every particle has a physics weight: 0 = kinematic (pinned to the animated
// pose), 1 = fully simulated, in between = a drive spring pulls it towards its animated offset
// from its simulated parent (a powered ragdoll: pose is kept, world position is not forced).
// That single per-bone weight gives partial ragdolls, hit reactions and blending back.
//
// Fixed internal time step, fixed iteration counts and no unordered containers: the same
// sequence of inputs always produces the same output on the same build.

#include <cstdint>
#include <span>
#include <vector>

#include "fd/procedural/ground.hpp"
#include "fd/skeleton/bone_mask.hpp"
#include "fd/skeleton/pose.hpp"

namespace fd::phys {

struct SphereCollider {
  Vec3 center;
  float radius = 0.5f;
};

struct CapsuleCollider {
  Vec3 a, b;
  float radius = 0.3f;
};

struct RagdollSettings {
  float total_mass = 70.0f;        // kg, shared out over the particles by relative mass
  Vec3 gravity{0.0f, -9.81f, 0.0f};
  float step = 1.0f / 240.0f;      // fixed internal time step, seconds
  int iterations = 6;              // constraint iterations per step
  int max_steps_per_update = 24;   // caps work after a frame spike (time beyond is dropped)
  float linear_damping = 0.6f;     // fraction of velocity lost per second
  float bend_compliance = 2e-4f;   // XPBD compliance of bend constraints (0 = rigid)
  float drive_stiffness = 900.0f;  // drive spring at physics weight 0 (1/s^2)
  float drive_damping = 50.0f;     // drive damping (1/s)
  float particle_radius = 0.06f;
  float friction = 0.7f;           // fraction of tangential motion removed on ground contact
};

struct RagdollParticle {
  BoneIndex bone = kInvalidBone;
  int parent = -1;       // parent particle, -1 for a ragdoll root
  Vec3 x, v;             // world position and velocity
  Vec3 target, target_v; // animated position and velocity
  float inv_mass = 1.0f;
  float weight = 1.0f;   // physics weight
  float radius = 0.06f;
};

class Ragdoll {
 public:
  RagdollSettings settings;

  /// One particle per bone with include.weight(bone) > 0, placed at the given world pose.
  /// `masses` are relative weights per bone (empty = equal), scaled so the simulated bones
  /// add up to settings.total_mass.
  Status build(const Skeleton& skeleton, const Transform& world, std::span<const Transform> model,
               const BoneMask& include, std::span<const float> masses = {});
  bool empty() const { return particles_.empty(); }

  /// Animated world-space targets for every particle, from a model pose. Call once per frame
  /// before step(); target velocities come from the previous call.
  void set_targets(const Transform& world, std::span<const Transform> model, float dt);
  void set_weight(BoneIndex bone, float weight);
  void set_all_weights(float weight);
  float weight(BoneIndex bone) const;
  /// Snaps every particle to its target with the target velocity (teleport / reset).
  void snap_to_targets();

  /// Advances by dt using fixed internal steps (leftover time carries to the next call).
  void update(float dt, const proc::GroundQuery* ground, std::span<const SphereCollider> spheres = {},
              std::span<const CapsuleCollider> capsules = {});
  /// Adds `impulse` (kg m/s, world) at the bone's particle.
  void apply_impulse(BoneIndex bone, Vec3 impulse);

  /// Rotates bones (and moves ragdoll roots) towards the simulated particles, per-bone by
  /// physics weight, preserving each bone's animated twist. Writes local and model pose.
  void write_pose(const Skeleton& skeleton, const Transform& world, std::span<Transform> local,
                  std::span<Transform> model) const;

  std::span<const RagdollParticle> particles() const { return particles_; }
  int particle_index(BoneIndex bone) const;
  /// Largest |length - rest| over bone constraints, metres.
  float constraint_error() const;
  float kinetic_energy() const;

 private:
  struct DistanceConstraint {
    int a, b;
    float rest;
    float compliance;
  };
  void substep(float h, const proc::GroundQuery* ground, std::span<const SphereCollider> spheres,
               std::span<const CapsuleCollider> capsules);
  void solve_distance(std::size_t constraint, float h);

  std::vector<RagdollParticle> particles_;
  std::vector<DistanceConstraint> constraints_;
  std::vector<int> bone_to_particle_;
  std::vector<std::vector<int>> children_;  // child particles per particle
  std::vector<Vec3> x_prev_;
  std::vector<float> lambda_;  // XPBD multipliers, reset every step
  std::vector<std::uint8_t> contact_;  // touched the ground this step
  std::vector<Vec3> contact_normal_;
  float accumulator_ = 0.0f;
  bool has_targets_ = false;
};

}  // namespace fd::phys
