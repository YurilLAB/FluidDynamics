#pragma once
// Animation layers: a base layer plus any number of override or additive layers, each with its
// own weight, bone mask and smoothly changing target weight. Typical stack:
//   0 base locomotion (state machine)        override, full body
//   1 upper-body action (reload, wave)        override, mask = spine_01 subtree (ramped)
//   2 breathing / lean / hit flinch           additive, any mask

#include <memory>
#include <string>
#include <vector>

#include "fd/anim/sources.hpp"

namespace fd::anim {

enum class LayerMode { Override, Additive };

struct LayerDesc {
  std::string name;
  PoseSource* source = nullptr;  // not owned
  LayerMode mode = LayerMode::Override;
  BoneMask mask;                 // empty = all bones
  float weight = 1.0f;
  /// Additive layers: delta = source - reference. Empty = the skeleton's bind pose.
  std::vector<Transform> additive_reference;
};

class LayerStack {
 public:
  explicit LayerStack(const Skeleton& skeleton);

  /// Returns the layer index. Layers are evaluated in the order they were added.
  int add_layer(LayerDesc desc);
  int find(std::string_view name) const;
  std::size_t size() const { return layers_.size(); }

  const std::string& name(int layer) const { return layers_[static_cast<std::size_t>(layer)].desc.name; }
  float weight(int layer) const { return layers_[static_cast<std::size_t>(layer)].weight; }
  /// Sets the weight immediately.
  void set_weight(int layer, float w);
  /// Moves the weight linearly to `target` over `blend_seconds` (0 = immediately).
  void blend_to(int layer, float target, float blend_seconds);
  void set_mask(int layer, BoneMask mask);
  void set_source(int layer, PoseSource* source);

  /// Advances sources of layers that are (or are becoming) visible, and layer weights.
  void advance(float dt);
  /// Evaluates the stack into `out` (skeleton.bone_count() bones). Allocation-free.
  void evaluate(std::span<Transform> out);

 private:
  struct Layer {
    LayerDesc desc;
    float weight = 1.0f;
    float target = 1.0f;
    float rate = 0.0f;  // weight units per second
  };
  const Skeleton* skeleton_;
  std::vector<Layer> layers_;
  std::vector<Transform> scratch_;
  std::vector<Transform> delta_;
};

}  // namespace fd::anim
