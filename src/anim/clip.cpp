#include "fd/anim/clip.hpp"

#include <algorithm>

namespace fd::anim {

namespace {

// Index of the last key with time <= t, and the blend factor towards the next key.
inline void locate(const std::vector<float>& times, float t, std::size_t& k, float& alpha) {
  const std::size_t n = times.size();
  if (t <= times.front()) {
    k = 0;
    alpha = 0.0f;
    return;
  }
  if (t >= times.back()) {
    k = n - 1;
    alpha = 0.0f;
    return;
  }
  const auto it = std::upper_bound(times.begin(), times.end(), t);
  k = static_cast<std::size_t>(it - times.begin()) - 1;
  const float t0 = times[k], t1 = times[k + 1];
  alpha = (t - t0) / (t1 - t0);
}

Vec3 sample_vec(const Channel<Vec3>& c, float t, Interpolation interp) {
  std::size_t k;
  float a;
  locate(c.times, t, k, a);
  if (a <= 0.0f || interp == Interpolation::Step) return c.values[k];
  return lerp(c.values[k], c.values[k + 1], a);
}

Quat sample_quat(const Channel<Quat>& c, float t, Interpolation interp) {
  std::size_t k;
  float a;
  locate(c.times, t, k, a);
  if (a <= 0.0f || interp == Interpolation::Step) return c.values[k];
  return nlerp(c.values[k], c.values[k + 1], a);
}

template <class T>
Status validate_channel(const Channel<T>& c, float duration, const std::string& what) {
  if (c.times.size() != c.values.size()) return {Errc::size_mismatch, what + ": times/values size differ"};
  for (std::size_t i = 0; i < c.times.size(); ++i) {
    const float t = c.times[i];
    if (!is_finite(t) || t < 0.0f || t > duration + 1e-4f) return {Errc::out_of_range, what + ": key time out of range"};
    if (i > 0 && !(t > c.times[i - 1])) return {Errc::invalid_argument, what + ": key times not increasing"};
    if (!is_finite(c.values[i])) return {Errc::non_finite, what + ": non-finite key"};
  }
  return Status::ok();
}

}  // namespace

float wrap_time(float time, float duration, bool loop) {
  if (duration <= 0.0f) return 0.0f;
  if (!loop) return clamp(time, 0.0f, duration);
  float t = std::fmod(time, duration);
  if (t < 0.0f) t += duration;
  return t;
}

Status AnimationClip::validate(const Skeleton& skeleton) const {
  if (tracks_.size() != skeleton.bone_count()) return {Errc::size_mismatch, "clip '" + name_ + "' track count"};
  if (!(duration_ > 0.0f) || !is_finite(duration_)) return {Errc::invalid_argument, "clip '" + name_ + "' duration"};
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    const std::string bone = "clip '" + name_ + "' bone '" + skeleton.name(static_cast<BoneIndex>(i)) + "'";
    if (auto s = validate_channel(tracks_[i].translation, duration_, bone + " translation"); !s) return s;
    if (auto s = validate_channel(tracks_[i].rotation, duration_, bone + " rotation"); !s) return s;
    if (auto s = validate_channel(tracks_[i].scale, duration_, bone + " scale"); !s) return s;
  }
  return Status::ok();
}

void AnimationClip::sample(float time, bool loop, std::span<const Transform> bind, std::span<Transform> out) const {
  const float t = wrap_time(time, duration_, loop);
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    const BoneTrack& tr = tracks_[i];
    Transform x = bind[i];
    if (!tr.translation.empty()) x.translation = sample_vec(tr.translation, t, interpolation);
    if (!tr.rotation.empty()) x.rotation = sample_quat(tr.rotation, t, interpolation);
    if (!tr.scale.empty()) x.scale = sample_vec(tr.scale, t, interpolation);
    out[i] = x;
  }
}

std::size_t AnimationClip::memory_bytes() const {
  std::size_t bytes = sizeof(*this) + tracks_.capacity() * sizeof(BoneTrack);
  for (const BoneTrack& tr : tracks_) {
    bytes += tr.translation.times.capacity() * sizeof(float) + tr.translation.values.capacity() * sizeof(Vec3);
    bytes += tr.rotation.times.capacity() * sizeof(float) + tr.rotation.values.capacity() * sizeof(Quat);
    bytes += tr.scale.times.capacity() * sizeof(float) + tr.scale.values.capacity() * sizeof(Vec3);
  }
  return bytes;
}

}  // namespace fd::anim
