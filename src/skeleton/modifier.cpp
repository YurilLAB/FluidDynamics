#include "fd/skeleton/modifier.hpp"

#include <algorithm>

#include "fd/core/algorithm.hpp"

namespace fd {

void ModifierPipeline::add(PoseModifier* m) {
  if (m == nullptr) return;
  order_.push_back(m);
}

PoseModifier* ModifierPipeline::add(std::unique_ptr<PoseModifier> m) {
  owned_.push_back(std::move(m));
  PoseModifier* raw = owned_.back().get();  // owned by owned_ from here on
  add(raw);
  return raw;
}

bool ModifierPipeline::remove(PoseModifier* m) {
  auto it = std::find(order_.begin(), order_.end(), m);
  if (it == order_.end()) return false;
  order_.erase(it);
  auto owned = std::find_if(owned_.begin(), owned_.end(), [m](const auto& p) { return p.get() == m; });
  if (owned != owned_.end()) owned_.erase(owned);
  return true;
}

void ModifierPipeline::sort_by_priority() {
  // Re-sorted every run (a handful of modifiers, allocation-free) so priority edits apply at once.
  insertion_sort(order_.begin(), order_.end(),
                 [](const PoseModifier* a, const PoseModifier* b) { return a->priority < b->priority; });
}

void ModifierPipeline::run(PoseContext& ctx) {
  sort_by_priority();
  reports_.resize(order_.size());
  const std::size_t n = ctx.local.size();
  before_.resize(n);

  for (std::size_t k = 0; k < order_.size(); ++k) {
    PoseModifier& m = *order_[k];
    ModifierReport& r = reports_[k];
    r = ModifierReport{m.name(), &m, false, false, 0, 0.0f};
    const float w = saturate(m.weight);
    if (!m.enabled || w <= 0.0f) continue;

    std::copy(ctx.local.begin(), ctx.local.end(), before_.begin());
    m.apply(ctx);
    r.applied = true;

    bool finite = true;
    for (std::size_t i = 0; i < n && finite; ++i) finite = is_finite(ctx.local[i]);
    if (!finite) {
      std::copy(before_.begin(), before_.end(), ctx.local.begin());
      ctx.refresh_model();
      r.reverted = true;
      ++faults_;
      continue;
    }

    bool changed = false;
    for (std::size_t i = 0; i < n; ++i) {
      Transform& out = ctx.local[i];
      const Transform& in = before_[i];
      if (w < 1.0f) {
        out = blend(in, out, w);
        changed = true;
      }
      const Quat delta = align_hemisphere(conjugate(in.rotation) * out.rotation, Quat::identity());
      const float a = angle(delta);
      r.max_rotation_change = std::max(r.max_rotation_change, std::min(a, m.max_rotation_delta));
      if (a > m.max_rotation_delta && a > 0.0f) {
        out.rotation = normalize(in.rotation * pow(delta, m.max_rotation_delta / a));
        ++r.clamped_bones;
        changed = true;
      }
    }
    if (changed) ctx.refresh_model();
  }
}

}  // namespace fd
