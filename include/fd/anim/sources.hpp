#pragma once
// Pose sources: anything that produces a local pose over time. Layers and state machine states
// hold sources, so clips, blend spaces, procedural generators and nested state machines all
// plug in the same way.

#include <functional>
#include <span>
#include <vector>

#include "fd/anim/blend.hpp"
#include "fd/anim/clip.hpp"

namespace fd::anim {

class PoseSource {
 public:
  virtual ~PoseSource() = default;
  virtual void advance(float dt) = 0;
  /// Writes a full local pose (skeleton.bone_count() bones) into `out`.
  virtual void evaluate(const Skeleton& skeleton, std::span<Transform> out) = 0;
  /// Phase in [0, 1) for cyclic sources; used to keep foot phase when switching sources.
  virtual float normalized_time() const { return 0.0f; }
  virtual void set_normalized_time(float /*t*/) {}
  virtual float duration() const { return 0.0f; }
};

/// Plays one clip.
class ClipPlayer final : public PoseSource {
 public:
  explicit ClipPlayer(const AnimationClip* clip = nullptr, bool looping = true) : loop(looping), clip_(clip) {}
  void set_clip(const AnimationClip* clip) { clip_ = clip; time_ = 0.0f; }
  const AnimationClip* clip() const { return clip_; }

  void advance(float dt) override;
  void evaluate(const Skeleton& skeleton, std::span<Transform> out) override;
  float normalized_time() const override;
  void set_normalized_time(float t) override;
  float duration() const override { return clip_ ? clip_->duration() : 0.0f; }
  float time() const { return time_; }

  float speed = 1.0f;
  bool loop = true;

 private:
  const AnimationClip* clip_ = nullptr;
  float time_ = 0.0f;
};

/// A fixed pose (e.g. a frozen transition source or a reference pose).
class StaticPose final : public PoseSource {
 public:
  StaticPose() = default;
  explicit StaticPose(std::vector<Transform> pose) : pose_(std::move(pose)) {}
  void set(std::span<const Transform> pose) { pose_.assign(pose.begin(), pose.end()); }
  void advance(float) override {}
  void evaluate(const Skeleton& skeleton, std::span<Transform> out) override;

 private:
  std::vector<Transform> pose_;
};

/// Phase-synchronised 1D blend space (e.g. walk -> run by speed). Clips of different lengths
/// advance through the same normalised phase, so feet stay in step while blending.
class BlendSpace1D final : public PoseSource {
 public:
  /// Clips must be added in increasing `position` order.
  void add(const AnimationClip* clip, float position);
  void set_parameter(float p) { parameter_ = p; }
  float parameter() const { return parameter_; }
  /// Weight of entry i at the current parameter (two neighbours at most are non-zero).
  float weight(std::size_t i) const;
  std::size_t size() const { return entries_.size(); }

  void advance(float dt) override;
  void evaluate(const Skeleton& skeleton, std::span<Transform> out) override;
  float normalized_time() const override { return phase_; }
  void set_normalized_time(float t) override;
  /// Weighted cycle duration at the current parameter.
  float duration() const override;

 private:
  struct Entry {
    const AnimationClip* clip;
    float position;
  };
  std::vector<Entry> entries_;
  float parameter_ = 0.0f;
  float phase_ = 0.0f;
  std::vector<Transform> scratch_;
  PoseAccumulator acc_;
};

/// Wraps a callable: fn(skeleton, time_seconds, out_pose). Handy for procedural motion.
class ProceduralSource final : public PoseSource {
 public:
  using Fn = std::function<void(const Skeleton&, float, std::span<Transform>)>;
  explicit ProceduralSource(Fn fn) : fn_(std::move(fn)) {}
  void advance(float dt) override { time_ += dt; }
  void evaluate(const Skeleton& skeleton, std::span<Transform> out) override { fn_(skeleton, time_, out); }

 private:
  Fn fn_;
  float time_ = 0.0f;
};

}  // namespace fd::anim
