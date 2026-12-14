#include "fd/physics/ragdoll.hpp"

#include <algorithm>
#include <cmath>

namespace fd::phys {

namespace {
Vec3 closest_on_segment(Vec3 p, Vec3 a, Vec3 b) {
  const Vec3 ab = b - a;
  const float len_sq = length_sq(ab);
  const float t = len_sq > 0.0f ? saturate(dot(p - a, ab) / len_sq) : 0.0f;
  return a + ab * t;
}

void push_out(Vec3& x, Vec3 center, float min_dist) {
  const Vec3 d = x - center;
  const float dist = length(d);
  if (dist < min_dist) x = center + normalize(d, Vec3::unit_y()) * min_dist;
}
}  // namespace

Status Ragdoll::build(const Skeleton& s, const Transform& world, std::span<const Transform> model, const BoneMask& include,
                      std::span<const float> masses) {
  particles_.clear();
  constraints_.clear();
  bone_to_particle_.assign(s.bone_count(), -1);
  for (std::size_t i = 0; i < s.bone_count(); ++i) {
    const auto b = static_cast<BoneIndex>(i);
    if (include.weight(b) <= 0.0f) continue;
    RagdollParticle p;
    p.bone = b;
    for (BoneIndex a = s.parent(b); a != kInvalidBone; a = s.parent(a)) {
      if (bone_to_particle_[static_cast<std::size_t>(a)] >= 0) {
        p.parent = bone_to_particle_[static_cast<std::size_t>(a)];
        break;
      }
    }
    p.x = p.target = transform_point(world, model[i].translation);
    p.inv_mass = i < masses.size() ? std::max(masses[i], 1e-3f) : 1.0f;  // relative mass for now
    p.radius = settings.particle_radius;
    bone_to_particle_[i] = static_cast<int>(particles_.size());
    particles_.push_back(p);
  }
  if (particles_.empty()) return {Errc::invalid_argument, "ragdoll mask selects no bones"};
  // Joints whose given mass is ~0 (e.g. a pelvis hanging off a root locator) still need inertia:
  // floor every relative mass at a quarter of the mean.
  float relative_sum = 0.0f;
  for (const RagdollParticle& p : particles_) relative_sum += p.inv_mass;
  const float floor_mass = 0.25f * relative_sum / static_cast<float>(particles_.size());
  relative_sum = 0.0f;
  for (RagdollParticle& p : particles_) relative_sum += (p.inv_mass = std::max(p.inv_mass, floor_mass));
  const float kg_per_unit = std::max(settings.total_mass, 1e-3f) / relative_sum;
  for (RagdollParticle& p : particles_) p.inv_mass = 1.0f / std::max(p.inv_mass * kg_per_unit, 0.05f);
  children_.assign(particles_.size(), {});
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    const int p = particles_[i].parent;
    if (p < 0) continue;
    children_[static_cast<std::size_t>(p)].push_back(static_cast<int>(i));
    const float rest = distance(particles_[i].x, particles_[static_cast<std::size_t>(p)].x);
    if (rest > 1e-4f) constraints_.push_back({static_cast<int>(i), p, rest, 0.0f});
    const int g = particles_[static_cast<std::size_t>(p)].parent;
    if (g >= 0) {
      const float bend = distance(particles_[i].x, particles_[static_cast<std::size_t>(g)].x);
      if (bend > 1e-4f) constraints_.push_back({static_cast<int>(i), g, bend, settings.bend_compliance});
    }
  }
  x_prev_.resize(particles_.size());
  contact_.assign(particles_.size(), 0);
  contact_normal_.assign(particles_.size(), Vec3::unit_y());
  lambda_.assign(constraints_.size(), 0.0f);
  accumulator_ = 0.0f;
  has_targets_ = false;
  return Status::ok();
}

int Ragdoll::particle_index(BoneIndex bone) const {
  if (bone < 0 || static_cast<std::size_t>(bone) >= bone_to_particle_.size()) return -1;
  return bone_to_particle_[static_cast<std::size_t>(bone)];
}

void Ragdoll::set_targets(const Transform& world, std::span<const Transform> model, float dt) {
  for (RagdollParticle& p : particles_) {
    const Vec3 t = transform_point(world, model[static_cast<std::size_t>(p.bone)].translation);
    p.target_v = has_targets_ && dt > 0.0f ? (t - p.target) / dt : Vec3::zero();
    p.target = t;
  }
  has_targets_ = true;
}

void Ragdoll::set_weight(BoneIndex bone, float w) {
  const int i = particle_index(bone);
  if (i >= 0) particles_[static_cast<std::size_t>(i)].weight = saturate(w);
}

void Ragdoll::set_all_weights(float w) {
  for (RagdollParticle& p : particles_) p.weight = saturate(w);
}

float Ragdoll::weight(BoneIndex bone) const {
  const int i = particle_index(bone);
  return i >= 0 ? particles_[static_cast<std::size_t>(i)].weight : 0.0f;
}

void Ragdoll::snap_to_targets() {
  for (RagdollParticle& p : particles_) {
    p.x = p.target;
    p.v = p.target_v;
  }
}

void Ragdoll::apply_impulse(BoneIndex bone, Vec3 impulse) {
  const int i = particle_index(bone);
  if (i < 0 || !is_finite(impulse)) return;
  RagdollParticle& p = particles_[static_cast<std::size_t>(i)];
  if (p.weight > 0.0f) p.v += impulse * p.inv_mass;
}

void Ragdoll::update(float dt, const proc::GroundQuery* ground, std::span<const SphereCollider> spheres,
                     std::span<const CapsuleCollider> capsules) {
  if (particles_.empty() || !(dt > 0.0f) || !is_finite(dt)) return;
  accumulator_ += dt;
  int steps = static_cast<int>(std::floor(accumulator_ / settings.step));
  if (steps > settings.max_steps_per_update) {
    steps = settings.max_steps_per_update;
    accumulator_ = 0.0f;  // drop the backlog rather than spiral
  } else {
    accumulator_ -= static_cast<float>(steps) * settings.step;
  }
  for (int i = 0; i < steps; ++i) substep(settings.step, ground, spheres, capsules);
}

void Ragdoll::solve_distance(std::size_t ci, float h) {
  const DistanceConstraint& c = constraints_[ci];
  RagdollParticle& a = particles_[static_cast<std::size_t>(c.a)];
  RagdollParticle& b = particles_[static_cast<std::size_t>(c.b)];
  const float wa = a.weight > 0.0f ? a.inv_mass : 0.0f;
  const float wb = b.weight > 0.0f ? b.inv_mass : 0.0f;
  const float alpha = c.compliance / (h * h);
  if (wa + wb + alpha <= 0.0f) return;
  const Vec3 d = a.x - b.x;
  const float len = length(d);
  if (len < 1e-9f) return;
  const Vec3 n = d / len;
  float& lambda = lambda_[ci];
  const float dl = (-(len - c.rest) - alpha * lambda) / (wa + wb + alpha);
  lambda += dl;
  a.x += n * (wa * dl);
  b.x -= n * (wb * dl);
}

void Ragdoll::substep(float h, const proc::GroundQuery* ground, std::span<const SphereCollider> spheres,
                      std::span<const CapsuleCollider> capsules) {
  const float damp = std::max(0.0f, 1.0f - settings.linear_damping * h);
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    RagdollParticle& p = particles_[i];
    x_prev_[i] = p.x;
    if (p.weight <= 0.0f) {
      p.x = p.target;
      p.v = p.target_v;
      continue;
    }
    // Powered-ragdoll drive: pull towards the animated offset from the *simulated* parent, so a
    // partly simulated bone keeps its pose relative to whatever its parent is doing instead of
    // fighting towards a world position the rest of the body has been knocked away from.
    Vec3 goal = p.target, goal_v = p.target_v;
    if (p.parent >= 0) {
      const RagdollParticle& par = particles_[static_cast<std::size_t>(p.parent)];
      goal = par.x + (p.target - par.target);
      goal_v = par.v + (p.target_v - par.target_v);
    }
    const float drive = 1.0f - p.weight;
    const Vec3 acc = settings.gravity * p.weight + (goal - p.x) * (settings.drive_stiffness * drive * drive) +
                     (goal_v - p.v) * (settings.drive_damping * drive);
    p.v = (p.v + acc * h) * damp;
    p.x += p.v * h;
  }
  std::fill(lambda_.begin(), lambda_.end(), 0.0f);
  for (int it = 0; it < settings.iterations; ++it) {
    for (std::size_t c = 0; c < constraints_.size(); ++c) solve_distance(c, h);
    for (std::size_t i = 0; i < particles_.size(); ++i) {
      RagdollParticle& p = particles_[i];
      if (p.weight <= 0.0f) continue;
      for (const SphereCollider& s : spheres) push_out(p.x, s.center, s.radius + p.radius);
      for (const CapsuleCollider& c : capsules) push_out(p.x, closest_on_segment(p.x, c.a, c.b), c.radius + p.radius);
      if (ground != nullptr) {
        if (auto hit = ground->raycast(p.x + Vec3{0.0f, 1.0f, 0.0f}, -Vec3::unit_y(), 1.0f + p.radius + 1.0f)) {
          const float depth = p.radius - dot(p.x - hit->point, hit->normal);
          if (depth > 0.0f) {
            p.x += hit->normal * depth;
            contact_[i] = 1;
            contact_normal_[i] = hit->normal;
          }
        }
      }
    }
  }
  // Friction for every particle that touched the ground during this step.
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    if (!contact_[i]) continue;
    contact_[i] = 0;
    RagdollParticle& p = particles_[i];
    p.x -= reject(p.x - x_prev_[i], contact_normal_[i]) * settings.friction;
  }
  const float inv_h = 1.0f / h;
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    RagdollParticle& p = particles_[i];
    if (p.weight > 0.0f) p.v = (p.x - x_prev_[i]) * inv_h;
  }
}

void Ragdoll::write_pose(const Skeleton& s, const Transform& world, std::span<Transform> local,
                         std::span<Transform> model) const {
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    const RagdollParticle& p = particles_[i];
    const float w = p.weight;
    if (w <= 0.0f) continue;
    const auto bi = static_cast<std::size_t>(p.bone);
    const BoneIndex parent_bone = s.parent(p.bone);
    if (p.parent < 0) {
      // Ragdoll root: follow the particle's position.
      model[bi].translation = lerp(model[bi].translation, inverse_transform_point(world, p.x), w);
      local[bi] = parent_bone == kInvalidBone ? model[bi] : to_local(model[static_cast<std::size_t>(parent_bone)], model[bi]);
    }
    const auto& kids = children_[i];
    if (kids.empty()) {
      update_model_from(s, p.bone, local, model);
      continue;
    }
    const Vec3 self_sim = inverse_transform_point(world, p.x);
    const RagdollParticle& c0 = particles_[static_cast<std::size_t>(kids[0])];
    const Vec3 cur0 = model[static_cast<std::size_t>(c0.bone)].translation - model[bi].translation;
    const Vec3 sim0 = inverse_transform_point(world, c0.x) - self_sim;
    // Swing: aim the bone at its first child. Twist: roll about that axis so a second child
    // lines up too, faded out as the two child directions approach parallel (where the roll is
    // ill-conditioned and would otherwise flip between frames).
    const Vec3 axis = normalize(sim0, normalize(cur0));
    Quat r = from_to(normalize(cur0), axis);
    if (kids.size() >= 2) {
      const RagdollParticle& c1 = particles_[static_cast<std::size_t>(kids[1])];
      const Vec3 cur1 = rotate(r, model[static_cast<std::size_t>(c1.bone)].translation - model[bi].translation);
      const Vec3 sim1 = inverse_transform_point(world, c1.x) - self_sim;
      const Vec3 a = reject(cur1, axis), b = reject(sim1, axis);
      const float la = length(a), lb = length(b);
      const float cond = std::min(la / std::max(length(cur1), 1e-6f), lb / std::max(length(sim1), 1e-6f));
      if (cond > 0.05f) {
        // The roll is also ambiguous near +-180 degrees (its sign flips), so fade it out there too.
        const float roll = signed_angle(a, b, axis);
        const float fade = smoothstep((cond - 0.05f) / 0.25f) * (1.0f - smoothstep((std::fabs(roll) - kHalfPi) / kHalfPi));
        r = normalize(from_axis_angle(axis, roll * fade) * r);
      }
    }
    set_model_rotation(s, p.bone, normalize(nlerp(Quat::identity(), r, w) * model[bi].rotation), local, model);
    update_model_from(s, p.bone, local, model);
  }
}

float Ragdoll::constraint_error() const {
  float e = 0.0f;
  for (const DistanceConstraint& c : constraints_) {
    if (c.compliance > 0.0f) continue;
    e = std::max(e, std::fabs(distance(particles_[static_cast<std::size_t>(c.a)].x, particles_[static_cast<std::size_t>(c.b)].x) - c.rest));
  }
  return e;
}

float Ragdoll::kinetic_energy() const {
  float e = 0.0f;
  for (const RagdollParticle& p : particles_) {
    if (p.weight > 0.0f) e += 0.5f * length_sq(p.v) / p.inv_mass;
  }
  return e;
}

}  // namespace fd::phys
