#pragma once
// Animation state machine with cross-fade transitions.
//
// Interrupting a transition never pops: the current blended output is frozen into a snapshot
// and the new transition fades from that snapshot. Transitions can carry the source state's
// phase into the target (walk -> run keeps the feet in step).

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "fd/anim/sources.hpp"

namespace fd::anim {

using StateId = int;
inline constexpr StateId kNoState = -1;
inline constexpr StateId kAnyState = -2;

/// Named float parameters (bools are 0/1). Linear lookup: state machines have few parameters.
class Parameters {
 public:
  void set(std::string_view name, float value);
  float get(std::string_view name, float fallback = 0.0f) const;
  void set_bool(std::string_view name, bool v) { set(name, v ? 1.0f : 0.0f); }
  bool get_bool(std::string_view name) const { return get(name) != 0.0f; }

 private:
  std::vector<std::pair<std::string, float>> values_;
};

struct Transition {
  StateId from = kAnyState;  // kAnyState: from every state except `to`
  StateId to = kNoState;
  float duration = 0.2f;     // seconds
  std::function<bool(const Parameters&)> condition;  // empty = always
  int priority = 0;          // lower wins when several are ready
  bool sync_phase = false;   // start `to` at the source state's normalised time
  bool interruptible = true; // may another transition cut in while this one runs
};

class StateMachine final : public PoseSource {
 public:
  StateId add_state(std::string name, std::unique_ptr<PoseSource> source);
  StateId find_state(std::string_view name) const;
  const std::string& state_name(StateId id) const { return states_[static_cast<std::size_t>(id)].name; }
  PoseSource& state_source(StateId id) { return *states_[static_cast<std::size_t>(id)].source; }
  void add_transition(Transition t);

  Parameters& params() { return params_; }
  const Parameters& params() const { return params_; }

  /// Jumps to `state` with no blend.
  void start(StateId state);
  /// Starts a cross-fade to `state` now, regardless of transition rules.
  void transition_to(StateId state, float duration, bool sync_phase = false);

  StateId current_state() const { return current_; }
  bool in_transition() const { return transition_time_ < transition_duration_; }
  /// 0 at the start of a transition, 1 when complete (or no transition).
  float transition_alpha() const;

  void advance(float dt) override;
  void evaluate(const Skeleton& skeleton, std::span<Transform> out) override;
  float normalized_time() const override;
  void set_normalized_time(float t) override;

 private:
  struct State {
    std::string name;
    std::unique_ptr<PoseSource> source;
  };
  void begin_transition(StateId to, float duration, bool sync_phase);

  std::vector<State> states_;
  std::vector<Transition> transitions_;
  Parameters params_;
  StateId current_ = kNoState;
  StateId previous_ = kNoState;   // kNoState while fading from the snapshot
  bool from_snapshot_ = false;
  bool current_interruptible_ = true;
  float transition_time_ = 0.0f;
  float transition_duration_ = 0.0f;
  StaticPose snapshot_;
  std::vector<Transform> last_output_;
  std::vector<Transform> scratch_;
};

}  // namespace fd::anim
