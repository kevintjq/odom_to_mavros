#ifndef ODOM_TO_MAVROS_LANDING_TASK_H
#define ODOM_TO_MAVROS_LANDING_TASK_H

// One process lifetime represents one flight. Recovery/failure never cancels
// a pending request; only successful sending completes the task.
class LandingTask
{
public:
  bool latch()
  {
    if (state_ != State::Monitoring) return false;
    state_ = State::Pending;
    return true;
  }
  void markSent()
  {
    if (state_ == State::Pending) state_ = State::Sent;
  }
  bool pending() const { return state_ == State::Pending; }
  bool sent() const { return state_ == State::Sent; }

private:
  enum class State { Monitoring, Pending, Sent };
  State state_ = State::Monitoring;
};
#endif
