#pragma once
// Keyframed animation clips. Each bone has independent translation / rotation / scale channels
// (matching glTF), so sparse clips cost nothing for untouched bones.

#include <span>
#include <string>
#include <vector>

#include "fd/skeleton/pose.hpp"

namespace fd::anim {

enum class Interpolation { Linear, Step };

template <class T>
struct Channel {
  std::vector<float> times;  // seconds, strictly increasing
  std::vector<T> values;     // one per time
  bool empty() const { return times.empty(); }
  void add(float t, const T& v) {
    times.push_back(t);
    values.push_back(v);
  }
};

struct BoneTrack {
  Channel<Vec3> translation;
  Channel<Quat> rotation;
  Channel<Vec3> scale;
  bool empty() const { return translation.empty() && rotation.empty() && scale.empty(); }
};

class AnimationClip {
 public:
  AnimationClip() = default;
  AnimationClip(std::string name, float duration, std::size_t bone_count)
      : name_(std::move(name)), duration_(duration), tracks_(bone_count) {}

  const std::string& name() const { return name_; }
  float duration() const { return duration_; }
  std::size_t track_count() const { return tracks_.size(); }
  BoneTrack& track(BoneIndex b) { return tracks_[static_cast<std::size_t>(b)]; }
  const BoneTrack& track(BoneIndex b) const { return tracks_[static_cast<std::size_t>(b)]; }

  Interpolation interpolation = Interpolation::Linear;

  /// Track count matches the skeleton, duration > 0, times strictly increasing inside
  /// [0, duration], value counts match, everything finite.
  Status validate(const Skeleton& skeleton) const;

  /// Samples every bone at `time` (wrapped when `loop`, clamped otherwise). Bones or channels
  /// without keys take their value from `bind`. `out` and `bind` need track_count() entries.
  void sample(float time, bool loop, std::span<const Transform> bind, std::span<Transform> out) const;

  /// Memory used by keyframe data, in bytes.
  std::size_t memory_bytes() const;

 private:
  std::string name_;
  float duration_ = 0.0f;
  std::vector<BoneTrack> tracks_;
};

/// Wraps or clamps a time into [0, duration].
float wrap_time(float time, float duration, bool loop);

}  // namespace fd::anim
