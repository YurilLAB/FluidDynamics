#include "fd/anim/layer_stack.hpp"

#include <algorithm>

namespace fd::anim {

LayerStack::LayerStack(const Skeleton& skeleton)
    : skeleton_(&skeleton), scratch_(skeleton.bone_count()), delta_(skeleton.bone_count()) {}

int LayerStack::add_layer(LayerDesc desc) {
  Layer l;
  l.weight = l.target = saturate(desc.weight);
  if (desc.mode == LayerMode::Additive && desc.additive_reference.size() != skeleton_->bone_count()) {
    desc.additive_reference.assign(skeleton_->bind_local().begin(), skeleton_->bind_local().end());
  }
  l.desc = std::move(desc);
  layers_.push_back(std::move(l));
  return static_cast<int>(layers_.size()) - 1;
}

int LayerStack::find(std::string_view name) const {
  for (std::size_t i = 0; i < layers_.size(); ++i) {
    if (layers_[i].desc.name == name) return static_cast<int>(i);
  }
  return -1;
}

void LayerStack::set_weight(int layer, float w) {
  Layer& l = layers_[static_cast<std::size_t>(layer)];
  l.weight = l.target = saturate(w);
  l.rate = 0.0f;
}

void LayerStack::blend_to(int layer, float target, float blend_seconds) {
  Layer& l = layers_[static_cast<std::size_t>(layer)];
  l.target = saturate(target);
  if (blend_seconds <= 0.0f) {
    l.weight = l.target;
    l.rate = 0.0f;
  } else {
    l.rate = std::fabs(l.target - l.weight) / blend_seconds;
  }
}

void LayerStack::set_mask(int layer, BoneMask mask) { layers_[static_cast<std::size_t>(layer)].desc.mask = std::move(mask); }

void LayerStack::set_source(int layer, PoseSource* source) { layers_[static_cast<std::size_t>(layer)].desc.source = source; }

void LayerStack::advance(float dt) {
  for (Layer& l : layers_) {
    if (l.weight != l.target) {
      const float step = l.rate * dt;
      l.weight = l.weight < l.target ? std::min(l.target, l.weight + step) : std::max(l.target, l.weight - step);
    }
    if (l.desc.source != nullptr && (l.weight > 0.0f || l.target > 0.0f)) l.desc.source->advance(dt);
  }
}

void LayerStack::evaluate(std::span<Transform> out) {
  const Skeleton& s = *skeleton_;
  std::copy(s.bind_local().begin(), s.bind_local().end(), out.begin());
  bool first = true;
  for (Layer& l : layers_) {
    if (l.desc.source == nullptr || l.weight <= 0.0f) continue;
    if (l.desc.mode == LayerMode::Override) {
      if (first && l.weight >= 1.0f && l.desc.mask.empty()) {
        l.desc.source->evaluate(s, out);  // base layer: write straight into the output
      } else {
        l.desc.source->evaluate(s, scratch_);
        blend_poses_masked(out, scratch_, l.weight, l.desc.mask, out);
      }
    } else {
      l.desc.source->evaluate(s, scratch_);
      make_additive(scratch_, l.desc.additive_reference, delta_);
      apply_additive(out, delta_, l.weight, l.desc.mask, out);
    }
    first = false;
  }
}

}  // namespace fd::anim
