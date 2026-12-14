#include "fd/retarget/retarget.hpp"

#include <algorithm>
#include <cmath>

namespace fd::retarget {

BoneMap BoneMap::by_name(const Skeleton& source, const Skeleton& target,
                         std::span<const std::pair<std::string, std::string>> overrides) {
  BoneMap m;
  m.target_to_source.assign(target.bone_count(), kInvalidBone);
  for (std::size_t i = 0; i < target.bone_count(); ++i) {
    m.target_to_source[i] = source.find(target.name(static_cast<BoneIndex>(i)));
  }
  for (const auto& [t, s] : overrides) {
    const BoneIndex ti = target.find(t);
    if (ti != kInvalidBone) m.target_to_source[static_cast<std::size_t>(ti)] = source.find(s);
  }
  return m;
}

std::size_t BoneMap::mapped_count() const {
  std::size_t n = 0;
  for (BoneIndex b : target_to_source) n += b != kInvalidBone ? 1 : 0;
  return n;
}

Status Retargeter::init(const Skeleton& source, const Skeleton& target, BoneMap map, BoneIndex source_hips,
                        BoneIndex target_hips) {
  if (map.target_to_source.size() != target.bone_count()) return {Errc::size_mismatch, "bone map size"};
  if (!source.valid_index(source_hips) || !target.valid_index(target_hips)) return {Errc::out_of_range, "hips bone"};
  for (BoneIndex s : map.target_to_source) {
    if (s != kInvalidBone && !source.valid_index(s)) return {Errc::out_of_range, "bone map entry"};
  }
  const float src_h = source.bind_model()[static_cast<std::size_t>(source_hips)].translation.y;
  const float dst_h = target.bind_model()[static_cast<std::size_t>(target_hips)].translation.y;
  if (std::fabs(src_h) < 1e-4f) return {Errc::invalid_argument, "source hips at zero height"};
  src_ = &source;
  dst_ = &target;
  map_ = std::move(map);
  src_hips_ = source_hips;
  dst_hips_ = target_hips;
  scale_ = dst_h / src_h;
  src_model_.resize(source.bone_count());
  dst_model_.resize(target.bone_count());
  return Status::ok();
}

void Retargeter::retarget(std::span<const Transform> source_local, std::span<Transform> target_local) {
  const Skeleton& src = *src_;
  const Skeleton& dst = *dst_;
  local_to_model(src, source_local, src_model_);
  for (std::size_t i = 0; i < dst.bone_count(); ++i) {
    const BoneIndex p = dst.parent(static_cast<BoneIndex>(i));
    const Transform parent = p == kInvalidBone ? Transform::identity() : dst_model_[static_cast<std::size_t>(p)];
    const Transform& bind_local = dst.bind_local()[i];
    const BoneIndex s = map_.target_to_source[i];
    Transform m;
    m.scale = parent.scale * bind_local.scale;
    if (s != kInvalidBone) {
      const auto si = static_cast<std::size_t>(s);
      m.rotation = normalize(src_model_[si].rotation * conjugate(src.bind_model()[si].rotation) * dst.bind_model()[i].rotation);
    } else {
      m.rotation = normalize(parent.rotation * bind_local.rotation);
    }
    if (static_cast<BoneIndex>(i) == dst_hips_) {
      const auto sh = static_cast<std::size_t>(src_hips_);
      m.translation = dst.bind_model()[i].translation + (src_model_[sh].translation - src.bind_model()[sh].translation) * scale_;
    } else if (p == kInvalidBone && s != kInvalidBone) {
      m.translation = src_model_[static_cast<std::size_t>(s)].translation * scale_;
    } else {
      m.translation = transform_point(parent, bind_local.translation);
    }
    dst_model_[i] = m;
    target_local[i] = p == kInvalidBone ? m : to_local(parent, m);
  }
}

anim::AnimationClip Retargeter::retarget_clip(const anim::AnimationClip& clip, float sample_rate) {
  const Skeleton& dst = *dst_;
  const float d = clip.duration();
  const int frames = std::max(2, static_cast<int>(std::ceil(d * sample_rate)) + 1);
  anim::AnimationClip out(clip.name(), d, dst.bone_count());
  std::vector<Transform> src_local(src_->bone_count()), dst_local(dst.bone_count());
  for (int f = 0; f < frames; ++f) {
    const float t = d * static_cast<float>(f) / static_cast<float>(frames - 1);
    clip.sample(t, false, src_->bind_local(), src_local);
    retarget(src_local, dst_local);
    for (std::size_t i = 0; i < dst.bone_count(); ++i) {
      anim::BoneTrack& tr = out.track(static_cast<BoneIndex>(i));
      tr.rotation.add(t, dst_local[i].rotation);
      if (static_cast<BoneIndex>(i) == dst_hips_ || dst.parent(static_cast<BoneIndex>(i)) == kInvalidBone) {
        tr.translation.add(t, dst_local[i].translation);
      }
    }
  }
  return out;
}

}  // namespace fd::retarget
