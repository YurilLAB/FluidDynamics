#pragma once
// Motion matching: instead of a hand-built graph of states and transitions, every frame of a
// set of clips is described by a feature vector (where the character is going, where its feet
// are and how they move), and at runtime the frame that best matches the desired trajectory and
// the current pose is found by search and played, cross-fading on every switch.
//
// Feature layout, all in character space (+Z forward, metres):
//   [0..5]   future root positions (x, z) at 3 times      (trajectory)
//   [6..11]  future facing directions (x, z) at 3 times   (trajectory)
//   [12..17] left / right foot position                   (pose)
//   [18..23] left / right foot velocity                   (pose)
//   [24..26] hips velocity                                (pose)
// Features are normalised per group (mean, one shared std per group, then weighted) so groups
// with different units compete fairly. Search is brute force over a flat, SIMD-friendly array;
// see docs/research for acceleration structures that are not needed at this database size.

#include <array>
#include <span>
#include <vector>

#include "fd/anim/blend.hpp"
#include "fd/anim/sources.hpp"

namespace fd::mm {

inline constexpr int kFeatureCount = 27;
inline constexpr int kFeatureStride = 28;  // padded to a multiple of 4

struct ClipEntry {
  const anim::AnimationClip* clip = nullptr;
  Vec3 velocity;          // character-space root velocity for in-place clips (m/s)
  float turn_rate = 0.0f; // radians per second about +Y
};

struct FeatureSettings {
  std::array<float, 3> trajectory_times{0.2f, 0.4f, 0.8f};
  BoneIndex left_foot = kInvalidBone, right_foot = kInvalidBone, hips = kInvalidBone;
  // Trajectory over pose: responsive by default. Raise the pose weights for smoother but
  // laggier selection when the database has plenty of transition data.
  float w_trajectory_position = 2.0f;
  float w_trajectory_direction = 1.5f;
  float w_foot_position = 0.75f;
  float w_foot_velocity = 0.5f;
  float w_hip_velocity = 0.75f;
  float sample_rate = 30.0f;
};

class MotionDatabase {
 public:
  Status build(const Skeleton& skeleton, std::vector<ClipEntry> clips, const FeatureSettings& settings);

  struct FrameRef {
    int clip = 0;
    float time = 0.0f;
  };
  struct Match {
    std::size_t frame = 0;
    float cost = 0.0f;
  };

  std::size_t frame_count() const { return refs_.size(); }
  FrameRef frame(std::size_t i) const { return refs_[i]; }
  std::size_t nearest_frame(int clip, float time) const;
  const ClipEntry& clip(int i) const { return clips_[static_cast<std::size_t>(i)]; }
  std::size_t clip_count() const { return clips_.size(); }
  const FeatureSettings& settings() const { return settings_; }

  std::span<const float> features(std::size_t frame) const;      // normalised
  std::span<const float> raw_features(std::size_t frame) const;  // character-space values
  void normalize_query(std::span<const float> raw, std::span<float> out) const;

  Match search(std::span<const float> normalized_query) const;         // SIMD where available
  Match search_scalar(std::span<const float> normalized_query) const;  // reference
  float cost(std::span<const float> normalized_query, std::size_t frame) const;

  std::size_t memory_bytes() const;

 private:
  std::vector<ClipEntry> clips_;
  std::vector<std::size_t> clip_offset_;
  std::vector<FrameRef> refs_;
  std::vector<float> raw_, data_;
  std::array<float, kFeatureStride> mean_{}, scale_{};
  FeatureSettings settings_;
};

/// A PoseSource that plays whatever the database search picks, with cross-fades.
class MotionMatcher final : public anim::PoseSource {
 public:
  explicit MotionMatcher(const MotionDatabase& db);

  float search_interval = 0.1f;   // seconds between searches
  float blend_time = 0.2f;
  float min_improvement = 0.1f;   // relative cost drop needed to switch
  bool use_simd = true;

  /// Desired trajectory in character space at the database's trajectory times.
  void set_trajectory(std::span<const Vec3> positions, std::span<const Vec3> directions);
  void force_frame(std::size_t frame);

  void advance(float dt) override;
  void evaluate(const Skeleton& skeleton, std::span<Transform> out) override;
  float normalized_time() const override;

  int current_clip() const { return cur_.clip; }
  float current_time() const { return cur_.time; }
  int switches() const { return switches_; }
  float last_cost() const { return last_cost_; }

 private:
  void search_now();
  const MotionDatabase* db_;
  MotionDatabase::FrameRef cur_, prev_;
  float blend_ = 1.0f;  // 1 = not blending
  float timer_ = 0.0f;
  int switches_ = 0;
  float last_cost_ = 0.0f;
  std::array<float, kFeatureStride> raw_query_{}, query_{};
  std::vector<Transform> scratch_;
};

}  // namespace fd::mm
