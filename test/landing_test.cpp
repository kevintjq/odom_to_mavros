#include "landing_task.h"
#include "safety_monitor.h"

#include <stdexcept>

static void check(bool ok, const char* message)
{
  if (!ok) throw std::runtime_error(message);
}

int main()
{
  using Fault = SafetyMonitor::Fault;
  SafetyMonitor health({}, 0);
  LandingTask task;
  check(!task.latch(0), "missing heartbeat");
  task.observe(1, true, false, "OFFBOARD");
  check(!task.latch(1), "disarmed");
  task.observe(2, true, true, "OFFBOARD");
  check(!task.latch(5), "stale heartbeat");
  check(health.fault(5) == Fault::StartupTimeout, "startup timeout");

  task.observe(6, true, true, "OFFBOARD");
  check(health.accept(6, 0), "valid first pose");
  health.reject(6.01);
  check(health.fault(6.02) == Fault::None, "single outlier");
  health.reject(6.04);
  health.reject(6.08);
  check(health.fault(6.08) == Fault::InvalidSequence, "persistent outliers");
  check(task.latch(6.08) && task.canSend(6.08), "first request");
  task.requested(6.08);
  check(health.accept(6.1, 0) && task.pending(), "input recovery must not cancel LAND");
  check(!task.canSend(8.09), "retry needs another heartbeat");
  task.observe(8.1, true, true, "OFFBOARD");
  check(task.canSend(8.1) && !task.confirmed(), "unconfirmed retry");
  task.requested(8.1);
  task.observe(9, true, true, "OFFBOARD");
  check(!task.canSend(9), "rate limit");
  task.observe(9.5, true, true, "AUTO.LAND");
  check(task.confirmed() && !task.canSend(10.2), "confirmed LAND");
  task.observe(11, true, true, "POSCTL");
  check(!task.latch(11), "do not fight pilot after confirmation");

  task.observe(12, true, false, "POSCTL");
  check(task.monitoring(), "disarm resets task");
  task.observe(13, true, true, "OFFBOARD");
  check(task.latch(13), "new flight");
  task.requested(13);
  task.observe(14, false, false, "");
  check(task.pending() && !task.canSend(15), "link loss");
  task.observe(16, true, true, "ALTCTL");
  check(!task.pending() && !task.confirmed() && !task.latch(16), "override");
  task.observe(17, true, false, "POSCTL");
  task.observe(18, true, true, "AUTO.LAND");
  check(task.latch(18) && task.confirmed() && !task.canSend(18), "already landing");
}
