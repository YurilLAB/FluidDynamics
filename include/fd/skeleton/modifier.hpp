#pragma once
// The post-animation pipeline. IK, foot placement, aim, grip correction and physical animation
// are all PoseModifiers run by one ModifierPipeline, in a fixed priority order, each with its
// own weight. The pipeline guards against modifiers fighting or blowing up:
//   * order is deterministic (stable sort by priority, then insertion order);
//   * each modifier's result is blended against its input by its weight;
//   * per-bone rotation change can be capped per modifier (max_rotation_delta);
//   * a modifier that produces non-finite values is reverted and reported.

#include <memory>
#include <span>
#include <string_view>
#include <vector>

#include "fd/skeleton/pose.hpp"

namespace fd {

/// Everything a modifier may read or write for one character for one frame.
struct PoseContext {
  const Skeleton* skeleton = nullptr;
  std::span<Transform> local;  // edited in place
  std::span<Transform> model;  // must stay consistent with `local` (use refresh_model)
  Transform world;             // character root in world space
  float dt = 0.0f;

  void refresh_model(BoneIndex from = 0) const { update_model_from(*skeleton, from, local, model); }
  Vec3 world_to_model(Vec3 p) const { return inverse_transform_point(world, p); }
  Vec3 model_to_world(Vec3 p) const { return transform_point(world, p); }
  Vec3 world_dir_to_model(Vec3 d) const { return rotate(conjugate(world.rotation), d); }
  Vec3 bone_model_position(BoneIndex b) const { return model[static_cast<std::size_t>(b)].translation; }
  Vec3 bone_world_position(BoneIndex b) const { return model_to_world(bone_model_position(b)); }
};

class PoseModifier {
 public:
  virtual ~PoseModifier() = default;
  virtual std::string_view name() const = 0;
  /// Edits ctx.local and keeps ctx.model consistent. Must not allocate per frame once warmed up.
  virtual void apply(PoseContext& ctx) = 0;

  bool enabled = true;
  float weight = 1.0f;            // blend of this modifier's output against its input
  int priority = 0;               // lower runs first
  float max_rotation_delta = kPi; // per-bone local rotation change cap per frame, radians
};

struct ModifierReport {
  std::string_view name;
  const PoseModifier* modifier = nullptr;  // identifies the modifier even when names repeat
  bool applied = false;
  bool reverted = false;      // produced non-finite values; input restored
  int clamped_bones = 0;      // bones limited by max_rotation_delta
  float max_rotation_change = 0.0f;  // largest local rotation change it made, radians
};

class ModifierPipeline {
 public:
  /// Non-owning: the caller keeps `m` alive while it is in the pipeline.
  void add(PoseModifier* m);
  /// Owning variant. Returns the raw pointer for later tweaking.
  PoseModifier* add(std::unique_ptr<PoseModifier> m);
  bool remove(PoseModifier* m);
  std::size_t size() const { return order_.size(); }
  /// Modifiers in run order (as of the last run; priorities are re-sorted every run).
  std::span<PoseModifier* const> modifiers() const { return order_; }

  void run(PoseContext& ctx);

  std::span<const ModifierReport> last_reports() const { return reports_; }
  /// Total modifier runs reverted for non-finite output since construction.
  int fault_count() const { return faults_; }

 private:
  void sort_by_priority();

  std::vector<PoseModifier*> order_;
  std::vector<std::unique_ptr<PoseModifier>> owned_;
  std::vector<ModifierReport> reports_;
  std::vector<Transform> before_;
  int faults_ = 0;
};

}  // namespace fd
