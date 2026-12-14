#include "fd/anim/state_machine.hpp"

#include <algorithm>

namespace fd::anim {

void Parameters::set(std::string_view name, float value) {
  for (auto& kv : values_) {
    if (kv.first == name) {
      kv.second = value;
      return;
    }
  }
  values_.emplace_back(std::string(name), value);
}

float Parameters::get(std::string_view name, float fallback) const {
  for (const auto& kv : values_) {
    if (kv.first == name) return kv.second;
  }
  return fallback;
}

// ---------------------------------------------------------------------------------------------
StateId StateMachine::add_state(std::string name, std::unique_ptr<PoseSource> source) {
  states_.push_back({std::move(name), std::move(source)});
  const auto id = static_cast<StateId>(states_.size() - 1);
  if (current_ == kNoState) start(id);
  return id;
}

StateId StateMachine::find_state(std::string_view name) const {
  for (std::size_t i = 0; i < states_.size(); ++i) {
    if (states_[i].name == name) return static_cast<StateId>(i);
  }
  return kNoState;
}

void StateMachine::add_transition(Transition t) { transitions_.push_back(std::move(t)); }

void StateMachine::start(StateId state) {
  current_ = state;
  previous_ = kNoState;
  from_snapshot_ = false;
  transition_time_ = transition_duration_ = 0.0f;
  current_interruptible_ = true;
}

float StateMachine::transition_alpha() const {
  if (!in_transition()) return 1.0f;
  return smoothstep(transition_time_ / transition_duration_);
}

void StateMachine::begin_transition(StateId to, float duration, bool sync_phase) {
  if (to == current_ || to < 0 || static_cast<std::size_t>(to) >= states_.size()) return;
  const float phase = current_ != kNoState ? states_[static_cast<std::size_t>(current_)].source->normalized_time() : 0.0f;
  if (in_transition() && !last_output_.empty()) {
    // Interrupted: fade from exactly what was on screen.
    snapshot_.set(last_output_);
    from_snapshot_ = true;
    previous_ = kNoState;
  } else {
    from_snapshot_ = false;
    previous_ = current_;
  }
  current_ = to;
  if (sync_phase) states_[static_cast<std::size_t>(to)].source->set_normalized_time(phase);
  transition_time_ = 0.0f;
  transition_duration_ = std::max(duration, 0.0f);
  if (transition_duration_ <= 0.0f) {
    previous_ = kNoState;
    from_snapshot_ = false;
  }
}

void StateMachine::transition_to(StateId state, float duration, bool sync_phase) {
  begin_transition(state, duration, sync_phase);
  current_interruptible_ = true;
}

void StateMachine::advance(float dt) {
  if (current_ == kNoState) return;
  if (!in_transition() || current_interruptible_) {
    const Transition* best = nullptr;
    for (const Transition& t : transitions_) {
      const bool from_ok = t.from == current_ || (t.from == kAnyState && t.to != current_);
      if (!from_ok || t.to == current_) continue;
      if (t.condition && !t.condition(params_)) continue;
      if (best == nullptr || t.priority < best->priority) best = &t;
    }
    if (best != nullptr) {
      begin_transition(best->to, best->duration, best->sync_phase);
      current_interruptible_ = best->interruptible;
    }
  }
  states_[static_cast<std::size_t>(current_)].source->advance(dt);
  if (in_transition()) {
    if (previous_ != kNoState) states_[static_cast<std::size_t>(previous_)].source->advance(dt);
    transition_time_ += dt;
    if (!in_transition()) {
      previous_ = kNoState;
      from_snapshot_ = false;
      current_interruptible_ = true;
    }
  }
}

void StateMachine::evaluate(const Skeleton& skeleton, std::span<Transform> out) {
  const std::size_t n = skeleton.bone_count();
  if (current_ == kNoState) {
    std::copy(skeleton.bind_local().begin(), skeleton.bind_local().end(), out.begin());
    return;
  }
  states_[static_cast<std::size_t>(current_)].source->evaluate(skeleton, out);
  if (in_transition() && (previous_ != kNoState || from_snapshot_)) {
    scratch_.resize(n);
    if (from_snapshot_) {
      snapshot_.evaluate(skeleton, scratch_);
    } else {
      states_[static_cast<std::size_t>(previous_)].source->evaluate(skeleton, scratch_);
    }
    blend_poses(scratch_, out, transition_alpha(), out);
  }
  last_output_.assign(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n));
}

float StateMachine::normalized_time() const {
  return current_ == kNoState ? 0.0f : states_[static_cast<std::size_t>(current_)].source->normalized_time();
}

void StateMachine::set_normalized_time(float t) {
  if (current_ != kNoState) states_[static_cast<std::size_t>(current_)].source->set_normalized_time(t);
}

}  // namespace fd::anim
