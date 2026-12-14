#include "fd/motion/motion_matching.hpp"

#include <algorithm>
#include <cmath>

#include "fd/core/simd.hpp"

namespace fd::mm {

namespace {
struct Group {
  int begin, end;
  float FeatureSettings::*weight;
};
constexpr Group kGroups[] = {
    {0, 6, &FeatureSettings::w_trajectory_position},  {6, 12, &FeatureSettings::w_trajectory_direction},
    {12, 18, &FeatureSettings::w_foot_position},      {18, 24, &FeatureSettings::w_foot_velocity},
    {24, 27, &FeatureSettings::w_hip_velocity},
};

Vec3 yaw_rotate(Vec3 v, float a) { return rotate(from_axis_angle(Vec3::unit_y(), a), v); }
}  // namespace

Status MotionDatabase::build(const Skeleton& s, std::vector<ClipEntry> clips, const FeatureSettings& settings) {
  if (clips.empty()) return {Errc::invalid_argument, "motion database needs clips"};
  for (BoneIndex b : {settings.left_foot, settings.right_foot, settings.hips}) {
    if (!s.valid_index(b)) return {Errc::out_of_range, "feature bone"};
  }
  for (const ClipEntry& c : clips) {
    if (c.clip == nullptr || c.clip->track_count() != s.bone_count()) return {Errc::size_mismatch, "clip / skeleton"};
  }
  if (!(settings.sample_rate > 0.0f)) return {Errc::invalid_argument, "sample rate"};
  clips_ = std::move(clips);
  settings_ = settings;
  refs_.clear();
  raw_.clear();
  clip_offset_.clear();
  const float h = 1.0f / settings.sample_rate;
  const std::size_t n = s.bone_count();
  std::vector<Transform> local(n), model(n), model_prev(n);
  const auto lf = static_cast<std::size_t>(settings.left_foot), rf = static_cast<std::size_t>(settings.right_foot),
             hp = static_cast<std::size_t>(settings.hips);

  for (std::size_t c = 0; c < clips_.size(); ++c) {
    const ClipEntry& e = clips_[c];
    clip_offset_.push_back(refs_.size());
    const int frames = std::max(1, static_cast<int>(std::floor(e.clip->duration() * settings.sample_rate)));
    for (int f = 0; f < frames; ++f) {
      const float t = static_cast<float>(f) * h;
      e.clip->sample(t, true, s.bind_local(), local);
      local_to_model(s, local, model);
      e.clip->sample(t - h, true, s.bind_local(), local);
      local_to_model(s, local, model_prev);
      float raw[kFeatureStride] = {};
      for (int k = 0; k < 3; ++k) {
        const float tau = settings.trajectory_times[static_cast<std::size_t>(k)];
        Vec3 p;
        constexpr int kSteps = 32;
        for (int i = 0; i < kSteps; ++i) {
          const float sm = (static_cast<float>(i) + 0.5f) * tau / kSteps;
          p += yaw_rotate(e.velocity, e.turn_rate * sm) * (tau / kSteps);
        }
        const Vec3 dir = yaw_rotate(Vec3::unit_z(), e.turn_rate * tau);
        raw[2 * k] = p.x;
        raw[2 * k + 1] = p.z;
        raw[6 + 2 * k] = dir.x;
        raw[6 + 2 * k + 1] = dir.z;
      }
      const Vec3 vl = (model[lf].translation - model_prev[lf].translation) / h + e.velocity;
      const Vec3 vr = (model[rf].translation - model_prev[rf].translation) / h + e.velocity;
      const Vec3 vh = (model[hp].translation - model_prev[hp].translation) / h + e.velocity;
      const Vec3 vals[] = {model[lf].translation, model[rf].translation, vl, vr, vh};
      for (int k = 0; k < 5; ++k) {
        raw[12 + 3 * k] = vals[k].x;
        raw[12 + 3 * k + 1] = vals[k].y;
        raw[12 + 3 * k + 2] = vals[k].z;
      }
      raw_.insert(raw_.end(), raw, raw + kFeatureStride);
      refs_.push_back({static_cast<int>(c), t});
    }
  }

  // Normalise: per-feature mean, one standard deviation per group, times the group weight.
  const std::size_t frames = refs_.size();
  mean_.fill(0.0f);
  scale_.fill(0.0f);
  for (std::size_t f = 0; f < frames; ++f) {
    for (int i = 0; i < kFeatureCount; ++i) mean_[static_cast<std::size_t>(i)] += raw_[f * kFeatureStride + static_cast<std::size_t>(i)];
  }
  for (int i = 0; i < kFeatureCount; ++i) mean_[static_cast<std::size_t>(i)] /= static_cast<float>(frames);
  for (const Group& g : kGroups) {
    double var = 0.0;
    for (std::size_t f = 0; f < frames; ++f) {
      for (int i = g.begin; i < g.end; ++i) {
        const double d = static_cast<double>(raw_[f * kFeatureStride + static_cast<std::size_t>(i)] - mean_[static_cast<std::size_t>(i)]);
        var += d * d;
      }
    }
    const float stdev = static_cast<float>(std::sqrt(var / static_cast<double>(frames * static_cast<std::size_t>(g.end - g.begin))));
    for (int i = g.begin; i < g.end; ++i) scale_[static_cast<std::size_t>(i)] = settings.*(g.weight) / std::max(stdev, 1e-4f);
  }
  data_.resize(raw_.size());
  for (std::size_t f = 0; f < frames; ++f) {
    normalize_query(std::span<const float>(raw_.data() + f * kFeatureStride, kFeatureStride),
                    std::span<float>(data_.data() + f * kFeatureStride, kFeatureStride));
  }
  return Status::ok();
}

std::size_t MotionDatabase::nearest_frame(int clip, float time) const {
  const auto c = static_cast<std::size_t>(clip);
  const std::size_t begin = clip_offset_[c];
  const std::size_t end = c + 1 < clip_offset_.size() ? clip_offset_[c + 1] : refs_.size();
  const long k = std::lround(time * settings_.sample_rate);
  return begin + static_cast<std::size_t>(std::clamp<long>(k, 0, static_cast<long>(end - begin) - 1));
}

std::span<const float> MotionDatabase::features(std::size_t f) const {
  return std::span<const float>(data_.data() + f * kFeatureStride, kFeatureStride);
}
std::span<const float> MotionDatabase::raw_features(std::size_t f) const {
  return std::span<const float>(raw_.data() + f * kFeatureStride, kFeatureStride);
}

void MotionDatabase::normalize_query(std::span<const float> raw, std::span<float> out) const {
  for (std::size_t i = 0; i < static_cast<std::size_t>(kFeatureStride); ++i) out[i] = (raw[i] - mean_[i]) * scale_[i];
}

float MotionDatabase::cost(std::span<const float> q, std::size_t frame) const {
  const float* f = &data_[frame * kFeatureStride];
  float c = 0.0f;
  for (int i = 0; i < kFeatureCount; ++i) {
    const float d = q[static_cast<std::size_t>(i)] - f[i];
    c += d * d;
  }
  return c;
}

MotionDatabase::Match MotionDatabase::search_scalar(std::span<const float> q) const {
  Match best{0, 3.4e38f};
  for (std::size_t f = 0; f < refs_.size(); ++f) {
    const float c = cost(q, f);
    if (c < best.cost) best = {f, c};
  }
  return best;
}

MotionDatabase::Match MotionDatabase::search(std::span<const float> q) const {
  if constexpr (!simd::kEnabled) {
    return search_scalar(q);
  } else {
    simd::f32x4 qv[kFeatureStride / 4];
    for (int k = 0; k < kFeatureStride / 4; ++k) qv[k] = simd::load(&q[static_cast<std::size_t>(4 * k)]);
    const simd::f32x4 ones = simd::splat(1.0f);
    Match best{0, 3.4e38f};
    const float* base = data_.data();
    for (std::size_t f = 0; f < refs_.size(); ++f) {
      const float* row = base + f * kFeatureStride;
      // Trajectory first (12 features): most frames are rejected there.
      simd::f32x4 acc = simd::splat(0.0f);
      for (int k = 0; k < 3; ++k) {
        const simd::f32x4 d = qv[k] - simd::load(row + 4 * k);
        acc = acc + d * d;
      }
      if (simd::first(simd::dot4(acc, ones)) >= best.cost) continue;
      for (int k = 3; k < kFeatureStride / 4; ++k) {
        const simd::f32x4 d = qv[k] - simd::load(row + 4 * k);
        acc = acc + d * d;
      }
      const float c = simd::first(simd::dot4(acc, ones));
      if (c < best.cost) best = {f, c};
    }
    return best;
  }
}

std::size_t MotionDatabase::memory_bytes() const {
  return (raw_.capacity() + data_.capacity()) * sizeof(float) + refs_.capacity() * sizeof(FrameRef) +
         clips_.capacity() * sizeof(ClipEntry) + clip_offset_.capacity() * sizeof(std::size_t);
}

// ---------------------------------------------------------------------------------------------
MotionMatcher::MotionMatcher(const MotionDatabase& db) : db_(&db) {}

void MotionMatcher::set_trajectory(std::span<const Vec3> positions, std::span<const Vec3> directions) {
  for (std::size_t k = 0; k < 3 && k < positions.size(); ++k) {
    raw_query_[2 * k] = positions[k].x;
    raw_query_[2 * k + 1] = positions[k].z;
  }
  for (std::size_t k = 0; k < 3 && k < directions.size(); ++k) {
    raw_query_[6 + 2 * k] = directions[k].x;
    raw_query_[6 + 2 * k + 1] = directions[k].z;
  }
}

void MotionMatcher::force_frame(std::size_t frame) {
  cur_ = prev_ = db_->frame(frame);
  blend_ = 1.0f;
}

void MotionMatcher::search_now() {
  const std::size_t here = db_->nearest_frame(cur_.clip, cur_.time);
  const auto pose = db_->raw_features(here);
  for (int i = 12; i < kFeatureCount; ++i) raw_query_[static_cast<std::size_t>(i)] = pose[static_cast<std::size_t>(i)];
  db_->normalize_query(raw_query_, query_);
  const MotionDatabase::Match m = use_simd ? db_->search(query_) : db_->search_scalar(query_);
  last_cost_ = m.cost;
  const MotionDatabase::FrameRef best = db_->frame(m.frame);
  const bool same_place = best.clip == cur_.clip && std::fabs(best.time - cur_.time) < 0.2f;
  if (!same_place && m.cost < db_->cost(query_, here) * (1.0f - min_improvement)) {
    prev_ = cur_;
    cur_ = best;
    blend_ = 0.0f;
    ++switches_;
  }
}

void MotionMatcher::advance(float dt) {
  auto step = [&](MotionDatabase::FrameRef& r) {
    r.time = anim::wrap_time(r.time + dt, db_->clip(r.clip).clip->duration(), true);
  };
  step(cur_);
  step(prev_);
  if (blend_ < 1.0f) blend_ = std::min(1.0f, blend_ + dt / std::max(blend_time, 1e-4f));
  timer_ += dt;
  if (timer_ >= search_interval) {
    timer_ = 0.0f;
    search_now();
  }
}

void MotionMatcher::evaluate(const Skeleton& skeleton, std::span<Transform> out) {
  db_->clip(cur_.clip).clip->sample(cur_.time, true, skeleton.bind_local(), out);
  if (blend_ < 1.0f) {
    scratch_.resize(skeleton.bone_count());
    db_->clip(prev_.clip).clip->sample(prev_.time, true, skeleton.bind_local(), scratch_);
    anim::blend_poses(scratch_, out, smoothstep(blend_), out);
  }
}

float MotionMatcher::normalized_time() const {
  const float d = db_->clip(cur_.clip).clip->duration();
  return d > 0.0f ? cur_.time / d : 0.0f;
}

}  // namespace fd::mm
