#include "fd/anim/sources.hpp"

#include <algorithm>

namespace fd::anim {

void ClipPlayer::advance(float dt) {
  if (clip_ == nullptr) return;
  time_ += dt * speed;
  if (loop) {
    time_ = wrap_time(time_, clip_->duration(), true);
  } else {
    time_ = clamp(time_, 0.0f, clip_->duration());
  }
}

void ClipPlayer::evaluate(const Skeleton& skeleton, std::span<Transform> out) {
  if (clip_ == nullptr || clip_->track_count() != skeleton.bone_count()) {
    std::copy(skeleton.bind_local().begin(), skeleton.bind_local().end(), out.begin());
    return;
  }
  clip_->sample(time_, loop, skeleton.bind_local(), out);
}

float ClipPlayer::normalized_time() const {
  const float d = duration();
  return d > 0.0f ? time_ / d : 0.0f;
}

void ClipPlayer::set_normalized_time(float t) { time_ = wrap_time(t, 1.0f, loop) * duration(); }

void StaticPose::evaluate(const Skeleton& skeleton, std::span<Transform> out) {
  if (pose_.size() != skeleton.bone_count()) {
    std::copy(skeleton.bind_local().begin(), skeleton.bind_local().end(), out.begin());
    return;
  }
  std::copy(pose_.begin(), pose_.end(), out.begin());
}

// ---------------------------------------------------------------------------------------------
void BlendSpace1D::add(const AnimationClip* clip, float position) { entries_.push_back({clip, position}); }

float BlendSpace1D::weight(std::size_t i) const {
  const std::size_t n = entries_.size();
  if (n == 0 || i >= n) return 0.0f;
  if (n == 1) return 1.0f;
  const float p = parameter_;
  if (p <= entries_.front().position) return i == 0 ? 1.0f : 0.0f;
  if (p >= entries_.back().position) return i == n - 1 ? 1.0f : 0.0f;
  for (std::size_t k = 0; k + 1 < n; ++k) {
    const float a = entries_[k].position, b = entries_[k + 1].position;
    if (p >= a && p <= b) {
      const float t = b > a ? (p - a) / (b - a) : 0.0f;
      if (i == k) return 1.0f - t;
      if (i == k + 1) return t;
      return 0.0f;
    }
  }
  return 0.0f;
}

float BlendSpace1D::duration() const {
  float d = 0.0f;
  for (std::size_t i = 0; i < entries_.size(); ++i) {
    if (entries_[i].clip != nullptr) d += weight(i) * entries_[i].clip->duration();
  }
  return d;
}

void BlendSpace1D::advance(float dt) {
  const float d = duration();
  if (d <= 0.0f) return;
  phase_ = wrap_time(phase_ + dt / d, 1.0f, true);
}

void BlendSpace1D::set_normalized_time(float t) { phase_ = wrap_time(t, 1.0f, true); }

void BlendSpace1D::evaluate(const Skeleton& skeleton, std::span<Transform> out) {
  const std::size_t n = skeleton.bone_count();
  scratch_.resize(n);
  acc_.reset(n);
  for (std::size_t i = 0; i < entries_.size(); ++i) {
    const float w = weight(i);
    const AnimationClip* clip = entries_[i].clip;
    if (w <= 0.0f || clip == nullptr || clip->track_count() != n) continue;
    clip->sample(phase_ * clip->duration(), true, skeleton.bind_local(), scratch_);
    acc_.add(scratch_, w);
  }
  acc_.finish(skeleton.bind_local(), out);
}

}  // namespace fd::anim
