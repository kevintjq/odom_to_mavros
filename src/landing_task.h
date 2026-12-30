#ifndef ODOM_TO_MAVROS_LANDING_TASK_H
#define ODOM_TO_MAVROS_LANDING_TASK_H

#include <string>

// All events are serialized by the watchdog queue. Times use a steady clock.
class LandingTask
{
public:
  static constexpr double kStateTimeout = 2.5;
  void observe(double now, bool connected, bool armed, const std::string& mode)
  {
    available_ = connected && armed && !mode.empty();
    observed_at_ = now;
    if (!connected) return;
    if (!armed) {
      state_ = State::Monitoring;
      return;
    }
    if (!available_) return;
    mode_ = mode;
    if (!pending()) return;
    if (mode == "AUTO.LAND") state_ = State::Confirmed;
    else if (mode != original_mode_) state_ = State::Override;
  }

  bool fresh(double now) const { return available_ && now - observed_at_ < kStateTimeout; }

  bool latch(double now)
  {
    if (state_ != State::Monitoring || !fresh(now)) return false;
    original_mode_ = mode_;
    state_ = mode_ == "AUTO.LAND" ? State::Confirmed : State::Pending;
    retry_at_ = 0;
    return true;
  }

  bool canSend(double now) const
  {
    return pending() && fresh(now) && now >= retry_at_;
  }

  void requested(double now)
  {
    state_ = State::Waiting;
    retry_at_ = now + 2.0;
    // A retry requires another heartbeat, even if the service call failed.
    available_ = false;
  }

  bool pending() const { return state_ == State::Pending || state_ == State::Waiting; }
  bool monitoring() const { return state_ == State::Monitoring; }
  bool confirmed() const { return state_ == State::Confirmed; }
  const char* name() const
  {
    switch (state_) {
      case State::Monitoring: return "Monitoring";
      case State::Pending: return "Pending";
      case State::Waiting: return "AwaitingMode";
      case State::Confirmed: return "Confirmed";
      case State::Override: return "ModeChanged";
    }
    return "Unknown";
  }

private:
  enum class State { Monitoring, Pending, Waiting, Confirmed, Override };
  State state_ = State::Monitoring;
  bool available_ = false;
  double observed_at_ = 0;
  double retry_at_ = 0;
  std::string mode_, original_mode_;
};
#endif
