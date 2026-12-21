#include "bounded_process.h"
#include "landing_task.h"
#include "safety_monitor.h"
#include <gtest/gtest.h>

using Fault = SafetyMonitor::Fault;
using Result = BoundedProcess::Result;

TEST(SafetyMonitor, UsesAgeAfterClockStep)
{
  SafetyMonitor monitor({}, 0);
  EXPECT_EQ(Fault::StartupTimeout, monitor.fault(5));
  ASSERT_TRUE(monitor.accept(5, 0));
  ASSERT_TRUE(monitor.accept(5.01, 0.19));
  EXPECT_EQ(Fault::None, monitor.fault(5.015));
  EXPECT_EQ(Fault::Timeout, monitor.fault(5.03));
  EXPECT_FALSE(monitor.accept(5.04, 0.2));
}

TEST(SafetyMonitor, CountAndTimeAreBothRequired)
{
  SafetyMonitor monitor({}, 0);
  ASSERT_TRUE(monitor.accept(0, 0));
  monitor.reject(0.01);
  monitor.reject(0.02);
  EXPECT_EQ(Fault::None, monitor.fault(0.07));
  monitor.reject(0.08);
  EXPECT_EQ(Fault::InvalidSequence, monitor.fault(0.081));
  ASSERT_TRUE(monitor.accept(0.09, 0));
  EXPECT_EQ(Fault::None, monitor.fault(0.10));
}

TEST(SafetyMonitor, GoodFrameKeepsWindowButExpiredSamplesLeave)
{
  SafetyMonitor monitor({}, 0);
  ASSERT_TRUE(monitor.accept(0, 0));
  for (int i = 1; i <= 8; ++i) monitor.reject(i * 0.01);
  ASSERT_TRUE(monitor.accept(0.09, 0));
  EXPECT_EQ(Fault::PoorQuality, monitor.fault(0.1));
  ASSERT_TRUE(monitor.accept(0.25, 0));
  EXPECT_EQ(Fault::None, monitor.fault(0.26));
}

TEST(SafetyMonitor, StartupAndMeasurementUseDifferentTimeouts)
{
  SafetyMonitor monitor({}, 0);
  EXPECT_EQ(Fault::None, monitor.fault(4.99));
  EXPECT_EQ(Fault::StartupTimeout, monitor.fault(5));
  ASSERT_TRUE(monitor.accept(5.01, 0.15));
  EXPECT_EQ(Fault::None, monitor.fault(5.05));
  EXPECT_EQ(Fault::Timeout, monitor.fault(5.07));
}

TEST(LandingTask, OnlyOneCompletion)
{
  LandingTask task;
  task.markSent();
  ASSERT_TRUE(task.latch("timeout"));
  EXPECT_FALSE(task.latch("quality"));
  EXPECT_TRUE(task.pending());
  EXPECT_EQ("timeout", task.reason());
  task.markSent();
  EXPECT_TRUE(task.sent());
  EXPECT_FALSE(task.latch("timeout"));
}

static Result waitForChange(BoundedProcess& process, double now)
{
  for (int i = 0; i < 2000; ++i) {
    const Result result = process.poll(now);
    if (result != Result::Running) return result;
    usleep(1000);
  }
  return Result::Running;
}

TEST(BoundedProcess, ReceiptSurvivesStalledCleanup)
{
  for (bool acknowledge : {false, true}) {
    BoundedProcess process;
    // Emulate a service worker without ROS or a flight controller.
    std::string script = "printf R >&0; read -rn1 cmd; [[ $cmd == L ]] || exit 2; ";
    if (acknowledge) script += "printf S >&0; ";
    script += "exec sleep 10";
    ASSERT_EQ(0, process.start("/bin/bash", {"-c", script}, 0, 2));
    ASSERT_EQ(Result::Ready, waitForChange(process, 0.1));
    ASSERT_EQ(0, process.send(0.1, 0.3));
    usleep(300000);
    EXPECT_EQ(acknowledge ? Result::Success : Result::TimedOut, waitForChange(process, 0.41));
    EXPECT_FALSE(process.running());
  }
}

TEST(BoundedProcess, ExitBeforeCommandCannotReportSuccess)
{
  BoundedProcess process;
  ASSERT_EQ(0, process.start("/bin/true", {}, 0, 2));
  EXPECT_EQ(Result::Failed, waitForChange(process, 0.1));
  EXPECT_FALSE(process.running());
  EXPECT_FALSE(process.ready());
}

TEST(BoundedProcess, StartupTimeoutAllowsReplacement)
{
  BoundedProcess process;
  ASSERT_EQ(0, process.start("/bin/sleep", {"10"}, 0, 2));
  EXPECT_EQ(Result::TimedOut, waitForChange(process, 2.1));
  ASSERT_EQ(0, process.start("/bin/bash", {"-c", "printf R >&0; read -rn1 c; [[ $c == L ]]"}, 3, 2));
  ASSERT_EQ(Result::Ready, waitForChange(process, 3.1));
  ASSERT_EQ(0, process.send(3.1, 0.3));
  EXPECT_EQ(Result::Success, waitForChange(process, 3.2));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
