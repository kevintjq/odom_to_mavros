#include "bounded_process.h"
#include "landing_task.h"
#include "safety_monitor.h"

#include <Eigen/Geometry>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <ros/callback_queue.h>
#include <ros/master.h>
#include <ros/network.h>
#include <ros/ros.h>
#include <ros/spinner.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

class LioToMavros
{
public:
  LioToMavros(ros::NodeHandle& nh, const ros::NodeHandle& pnh)
  {
    loadParameters(pnh);
    loadExtrinsic(pnh);
    std::string input = "/Odometry";
    std::string output = "/mavros/vision_pose/pose";
    readParameter(pnh, "input_topic", input);
    readParameter(pnh, "output_topic", output);
    vision_pub_ = nh.advertise<geometry_msgs::PoseStamped>(output, 1);
    diagnostics_pub_ = nh.advertise<diagnostic_msgs::DiagnosticArray>("/diagnostics", 1);
    land_service_name_ = nh.resolveName("/mavros/set_mode");
    odom_sub_ = nh.subscribe(input, 1, &LioToMavros::odomCallback, this,
                             ros::TransportHints().tcpNoDelay());
    diagnostics_timer_ = nh.createSteadyTimer(
        ros::WallDuration(1.0), &LioToMavros::diagnosticsCallback, this);
    ROS_INFO("LIO %s -> vision %s", odom_sub_.getTopic().c_str(), vision_pub_.getTopic().c_str());

    if (!land_enabled_) return;
    if (::access("/proc/self/exe", X_OK) != 0)
      throw std::runtime_error("Cannot execute LAND worker");
    prepareLandWorker();
    ros::NodeHandle watchdog(nh);
    watchdog.setCallbackQueue(&watchdog_queue_);
    state_sub_ = watchdog.subscribe("/mavros/state", 1, &LioToMavros::stateCallback, this);
    watchdog_timer_ = watchdog.createSteadyTimer(
        ros::WallDuration(0.01), &LioToMavros::watchdogCallback, this);
    watchdog_spinner_.start();
  }

  ~LioToMavros()
  {
    watchdog_timer_.stop();
    watchdog_spinner_.stop();
  }

private:
  static double steadyNow() { return ros::SteadyTime::now().toSec(); }

  static const char* faultName(SafetyMonitor::Fault fault)
  {
    switch (fault) {
      case SafetyMonitor::Fault::StartupTimeout: return "no valid odometry before startup deadline";
      case SafetyMonitor::Fault::PoorQuality: return "high invalid odometry ratio";
      case SafetyMonitor::Fault::Timeout: return "measurement timeout";
      case SafetyMonitor::Fault::InvalidSequence: return "continuous invalid poses";
      default: return "none";
    }
  }

  void prepareLandWorker()
  {
    if (steadyNow() < next_worker_start_) return;
    const int error = worker_.start("/proc/self/exe",
        {"--land-service-worker", land_service_name_, "__master:=" + ros::master::getURI(),
         "__hostname:=" + ros::network::getHost()}, steadyNow(), worker_startup_timeout_);
    if (error) {
      next_worker_start_ = steadyNow() + kLandRetryInterval;
      land_result_ = std::string("Cannot prepare LAND worker: ") + std::strerror(error);
      ROS_ERROR("%s", land_result_.c_str());
    }
  }

  void stateCallback(const mavros_msgs::State::ConstPtr& msg)
  {
    // MAVROS latches /state. Do not act on an old heartbeat at startup.
    const auto stamp = msg->header.stamp;
    const double age = secondsBetween(ros::Time::now(), stamp);
    const bool valid = msg->connected && !stamp.isZero() &&
        age >= -kMaxFutureOffset && age < LandingTask::kStateTimeout;

    std::lock_guard<std::mutex> lock(land_mutex_);
    const bool was_pending = land_task_.pending();
    land_task_.observe(steadyNow() - std::max(0.0, age), valid, msg->armed, msg->mode);
    if (land_task_.monitoring()) land_result_ = "not requested";
    if (was_pending && !land_task_.pending())
      ROS_WARN("LAND task: %s (FCU mode: %s)", land_task_.name(), msg->mode.c_str());
  }

  void pollLandWorker(double now)
  {
    using Result = BoundedProcess::Result;
    const auto result = worker_.poll(now);
    if (result == Result::None) return;
    if (result == Result::Success) {
      land_result_ = "Mode request sent; awaiting FCU heartbeat";
      return;
    }
    land_result_ = result == Result::TimedOut ? "LAND worker timed out" : "LAND worker failed";
    next_worker_start_ = now + kLandRetryInterval;
    ROS_ERROR("%s", land_result_.c_str());
  }

  void watchdogCallback(const ros::SteadyTimerEvent&)
  {
    if (!ros::ok() || ros::isShuttingDown()) return;
    const double now = steadyNow();
    const auto fault = safety_->fault(now);
    std::lock_guard<std::mutex> lock(land_mutex_);
    pollLandWorker(now);  // Always reap, even if the heartbeat arrived first.
    if (fault != SafetyMonitor::Fault::None && land_task_.latch(now))
      ROS_ERROR("LIO failure: %s. LAND task: %s", faultName(fault), land_task_.name());

    if (!land_task_.monitoring() && !land_task_.pending()) return;
    if (!worker_.running()) return prepareLandWorker();
    if (!worker_.ready() || !land_task_.canSend(now)) return;

    const int error = worker_.send(now, land_service_timeout_);
    if (error) {
      land_result_ = std::string("Cannot command LAND worker: ") + std::strerror(error);
      ROS_ERROR_THROTTLE(1.0, "%s", land_result_.c_str());
      return;
    }
    land_task_.requested(now);
    land_result_ = "AUTO.LAND request in progress";
    ROS_WARN("%s", land_result_.c_str());
  }

  void reject(uint64_t& counter, const char* reason)
  {
    ++counter;
    safety_->reject(steadyNow());
    ROS_WARN_THROTTLE(1.0, "Rejected odometry: %s", reason);
  }

  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
  {
    ++received_count_;
    last_receive_time_ = ros::SteadyTime::now();
    receive_times_.push_back(last_receive_time_);
    updateFrequency(last_receive_time_);

    const auto& stamp = msg->header.stamp;
    const ros::Time now = ros::Time::now();
    if (!ros::Time::isValid() || now.isZero() || stamp.isZero() || stamp.nsec >= 1000000000U)
      return reject(dropped_timestamp_count_, "invalid clock or stamp");
    if (stamp <= last_stamp_)
      return reject(dropped_timestamp_count_, "duplicate or out of order");

    last_delay_sec_ = secondsBetween(now, stamp);
    if (!validAge(last_delay_sec_))
      return reject(dropped_timestamp_count_, "measurement age");

    const auto& pose = msg->pose.pose;
    const auto& p = pose.position;
    const auto& q = pose.orientation;
    Eigen::Vector3d position(p.x, p.y, p.z);
    Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
    if (!position.allFinite() || !orientation.coeffs().allFinite())
      return reject(dropped_invalid_count_, "non-finite pose");

    for (int axis = 0; axis < 6; ++axis) {
      const double variance = msg->pose.covariance[7 * axis];
      const double limit = axis < 3 ? 4.0 : 1.0;
      if (!std::isfinite(variance) || variance < 0.0 || variance > limit)
        return reject(dropped_drift_count_, "covariance");
    }

    const double norm = orientation.norm();
    if (!std::isfinite(norm) || norm < 1e-6)
      return reject(dropped_invalid_count_, "quaternion norm");
    orientation.coeffs() /= norm;

    // T_world_fcu = T_world_lio * inverse(T_fcu_lio), including the lever arm.
    const Eigen::Isometry3d world_from_lio = Eigen::Translation3d(position) * orientation;
    const Eigen::Isometry3d world_from_fcu = world_from_lio * lio_from_fcu_;
    position = world_from_fcu.translation();
    orientation = Eigen::Quaterniond(world_from_fcu.linear());
    orientation.normalize();
    if (!position.allFinite() || !orientation.coeffs().allFinite() ||
        position.cwiseAbs().maxCoeff() > std::numeric_limits<float>::max())
      return reject(dropped_invalid_count_, "outside MAVLink range");

    if (published_count_ != 0) {
      const double dt = secondsBetween(stamp, last_stamp_);
      const double distance = (position - last_position_).norm();
      const double angle = Eigen::AngleAxisd(last_orientation_.inverse() * orientation).angle();
      if (distance > max_linear_speed_ * dt || angle > max_angular_speed_rad_ * dt)
        return reject(dropped_drift_count_, "implausible motion");
    }

    // Recheck age after processing. Charge time spent sampling the ROS clock.
    const double sampled_at = steadyNow();
    const ros::Time publish_now = ros::Time::now();
    const double source_age = secondsBetween(publish_now, stamp);
    const double checked_at = steadyNow();
    const double age = std::max(0.0, source_age) + (checked_at - sampled_at);
    if (!ros::Time::isValid() || publish_now.isZero() || source_age < -kMaxFutureOffset ||
        !validAge(age) || !safety_->accept(checked_at, age))
      return reject(dropped_timestamp_count_, "expired before publish");

    last_stamp_ = stamp;
    last_position_ = position;
    last_orientation_ = orientation;
    geometry_msgs::PoseStamped output;
    output.header.stamp = stamp;
    output.header.frame_id = frame_id_;
    output.pose.position.x = position.x();
    output.pose.position.y = position.y();
    output.pose.position.z = position.z();
    output.pose.orientation.x = orientation.x();
    output.pose.orientation.y = orientation.y();
    output.pose.orientation.z = orientation.z();
    output.pose.orientation.w = orientation.w();
    vision_pub_.publish(output);
    last_publish_time_ = ros::SteadyTime::now();
    ++published_count_;
  }

  // ROS Time uses unsigned seconds. Subtracting directly into a signed
  // ros::Duration throws for some valid wire encodings, before age checks.
  static double secondsBetween(const ros::Time& a, const ros::Time& b)
  {
    return (static_cast<int64_t>(a.toNSec()) - static_cast<int64_t>(b.toNSec())) / 1e9;
  }

  bool validAge(double age) const
  {
    return age >= -kMaxFutureOffset && age < max_message_age_;
  }

  double updateFrequency(ros::SteadyTime now)
  {
    while (!receive_times_.empty() && (now - receive_times_.front()).toSec() > 2.0)
      receive_times_.pop_front();
    if (receive_times_.size() < 2) return 0.0;
    const double span = (receive_times_.back() - receive_times_.front()).toSec();
    if (span <= 1e-6) return 0.0;
    const double hz = (receive_times_.size() - 1) / span;
    if (nominal_input_frequency_ == 0 && span >= 1.0) {
      nominal_input_frequency_ = hz;
      max_message_age_ = std::min(vision_pose_timeout_sec_, std::max(0.2, 3.0 / hz));
    }
    return hz;
  }

  void diagnosticsCallback(const ros::SteadyTimerEvent&)
  {
    using Status = diagnostic_msgs::DiagnosticStatus;
    diagnostic_msgs::DiagnosticArray array;
    array.header.stamp = ros::Time::now();
    array.status.resize(1);
    Status& status = array.status.front();
    status.name = "odom_to_mavros/input";
    status.hardware_id = "odom_to_mavros";
    const auto report = [&](uint8_t level, const char* message) {
      status.level = level;
      status.message = message;
    };
    const auto add = [&](const char* key, const std::string& value) {
      status.values.emplace_back();
      status.values.back().key = key;
      status.values.back().value = value;
    };

    const auto now = ros::SteadyTime::now();
    const double frequency = updateFrequency(now);
    const double receive_age = received_count_ ? (now - last_receive_time_).toSec() : 0.0;
    const double publish_age = published_count_ ? (now - last_publish_time_).toSec() : 0.0;
    const auto subscribers = vision_pub_.getNumSubscribers();
    const auto other_drops = dropped_invalid_count_ + dropped_timestamp_count_;
    const auto fault = safety_->fault(now.toSec());

    std::unique_lock<std::mutex> lock(land_mutex_);
    const bool ready = worker_.ready();
    const bool pending = land_task_.pending();
    const bool confirmed = land_task_.confirmed();
    const bool triggered = !land_task_.monitoring();
    const bool eligible = land_task_.fresh(now.toSec());
    const char* task_state = land_task_.name();
    const std::string result = confirmed ? "FCU reports AUTO.LAND" :
        triggered && !pending ? "FCU mode changed; retries stopped" : land_result_;
    lock.unlock();

    if (fault != SafetyMonitor::Fault::None)
      report(Status::ERROR, faultName(fault));
    else if (pending)
      report(Status::ERROR, "AUTO.LAND request pending despite input recovery");
    else if (triggered)
      report(Status::WARN, result.c_str());
    else if (land_enabled_ && !eligible)
      report(Status::WARN, "LAND inhibited: waiting for fresh connected, armed FCU state");
    else if (land_enabled_ && !ready)
      report(Status::WARN, "LAND worker not ready");
    else if (!received_count_)
      report(Status::WARN, "Waiting for odometry");
    else if (receive_age > max_message_age_)
      report(Status::ERROR, "Odometry input is stale");
    else if (!subscribers)
      report(Status::WARN, "No vision pose subscribers");
    else if (frequency < nominal_input_frequency_ * 0.5)
      report(Status::WARN, "Odometry input frequency is low");
    else if (dropped_drift_count_ != previous_drift_count_)
      report(Status::WARN, "Odometry quality or motion check rejected messages");
    else if (other_drops != previous_other_drops_)
      report(Status::WARN, "Some odometry messages were rejected");
    else
      report(Status::OK, "Odometry input healthy");
    previous_drift_count_ = dropped_drift_count_;
    previous_other_drops_ = other_drops;

    add("input_topic", odom_sub_.getTopic());
    add("output_topic", vision_pub_.getTopic());
    add("output_subscribers", std::to_string(subscribers));
    add("land_service", land_service_name_);
    add("land_worker_ready", ready ? "true" : "false");
    add("land_fcu_eligible", eligible ? "true" : "false");
    add("land_state", land_enabled_ ? task_state : "Disabled");
    add("received_count", std::to_string(received_count_));
    add("published_count", std::to_string(published_count_));
    add("invalid_drop_count", std::to_string(dropped_invalid_count_));
    add("timestamp_drop_count", std::to_string(dropped_timestamp_count_));
    add("drift_check_drop_count", std::to_string(dropped_drift_count_));
    add("frequency_hz", std::to_string(frequency));
    add("nominal_frequency_hz", std::to_string(nominal_input_frequency_));
    add("last_receive_age_sec", std::to_string(receive_age));
    add("last_publish_age_sec", std::to_string(publish_age));
    add("last_message_delay_sec", std::to_string(last_delay_sec_));
    add("vision_pose_timeout_sec", std::to_string(vision_pose_timeout_sec_));
    add("land_service_timeout_sec", std::to_string(land_service_timeout_));
    add("vision_pose_timeout_protection_enabled", land_enabled_ ? "true" : "false");
    add("auto_land_triggered", triggered ? "true" : "false");
    add("auto_land_result", result);
    diagnostics_pub_.publish(array);
  }

  template<class T>
  static void readParameter(const ros::NodeHandle& pnh, const std::string& key, T& value)
  {
    if (pnh.hasParam(key) && !pnh.getParam(key, value))
      throw std::runtime_error("Invalid parameter type: " + key);
  }

  static void readParameter(const ros::NodeHandle& pnh, const std::string& key, int& value)
  {
    if (!pnh.hasParam(key)) return;
    XmlRpc::XmlRpcValue raw;
    if (!pnh.getParam(key, raw) || raw.getType() != XmlRpc::XmlRpcValue::TypeInt)
      throw std::runtime_error(key + " must be an integer");
    value = static_cast<int>(raw);
  }

  void loadParameters(const ros::NodeHandle& pnh)
  {
    SafetyMonitor::Config health;
    int min_invalid = health.consecutive_invalid_count;
    int min_samples = health.quality_min_samples;
    double flight_speed = 5.0;
    double angular_speed_deg = 180.0;
    readParameter(pnh, "frame_id", frame_id_);
    readParameter(pnh, "max_flight_speed", flight_speed);
    readParameter(pnh, "max_angular_speed", angular_speed_deg);
    readParameter(pnh, "vision_pose_timeout", health.measurement_timeout);
    readParameter(pnh, "invalid_pose_timeout", health.invalid_duration);
    readParameter(pnh, "invalid_pose_min_count", min_invalid);
    readParameter(pnh, "startup_timeout", health.startup_timeout);
    readParameter(pnh, "quality_window", health.quality_window);
    readParameter(pnh, "max_invalid_ratio", health.max_invalid_ratio);
    readParameter(pnh, "quality_min_samples", min_samples);
    readParameter(pnh, "enable_vision_pose_timeout_protection", land_enabled_);
    readParameter(pnh, "land_service_timeout", land_service_timeout_);
    readParameter(pnh, "land_worker_startup_timeout", worker_startup_timeout_);

    for (double value : {flight_speed, angular_speed_deg, health.measurement_timeout,
                         health.invalid_duration, health.startup_timeout, health.quality_window,
                         land_service_timeout_, worker_startup_timeout_})
      if (!std::isfinite(value) || value <= 0.0)
        throw std::runtime_error("Speed/time parameters must be finite and positive");
    if (min_invalid < 2 || min_samples < 2 || min_samples > SafetyMonitor::kMaxSamples ||
        !(health.max_invalid_ratio > 0.0 && health.max_invalid_ratio <= 1.0) ||
        health.quality_window <= health.invalid_duration)
      throw std::runtime_error("Invalid odometry quality thresholds");

    health.consecutive_invalid_count = min_invalid;
    health.quality_min_samples = min_samples;
    vision_pose_timeout_sec_ = health.measurement_timeout;
    max_message_age_ = health.measurement_timeout;
    max_linear_speed_ = flight_speed * 2.0;
    max_angular_speed_rad_ = angular_speed_deg * std::acos(-1.0) / 180.0;
    safety_.reset(new SafetyMonitor(health, steadyNow()));
  }

  void loadExtrinsic(const ros::NodeHandle& pnh)
  {
    for (const std::string group : {"extrinsic", "extrinsic/translation", "extrinsic/rotation"}) {
      XmlRpc::XmlRpcValue value;
      if (pnh.hasParam(group) &&
          (!pnh.getParam(group, value) || value.getType() != XmlRpc::XmlRpcValue::TypeStruct))
        throw std::runtime_error(group + " must be a parameter mapping");
    }

    Eigen::Vector3d offset = Eigen::Vector3d::Zero();
    Eigen::Vector3d rpy = Eigen::Vector3d::Zero();
    std::string unit = "rad";
    readParameter(pnh, "extrinsic/translation/x", offset.x());
    readParameter(pnh, "extrinsic/translation/y", offset.y());
    readParameter(pnh, "extrinsic/translation/z", offset.z());
    readParameter(pnh, "extrinsic/rotation/roll", rpy.x());
    readParameter(pnh, "extrinsic/rotation/pitch", rpy.y());
    readParameter(pnh, "extrinsic/rotation/yaw", rpy.z());
    readParameter(pnh, "extrinsic/rotation/unit", unit);
    if (!offset.allFinite() || !rpy.allFinite())
      throw std::runtime_error("Non-finite extrinsic");
    if (unit == "deg" || unit == "degree" || unit == "degrees")
      rpy *= std::acos(-1.0) / 180.0;
    else if (unit != "rad" && unit != "radian" && unit != "radians")
      throw std::runtime_error("Unknown extrinsic/rotation/unit: " + unit);

    const Eigen::Quaterniond rotation =
        Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX());
    const Eigen::Isometry3d fcu_from_lio = Eigen::Translation3d(offset) * rotation;
    const auto R = fcu_from_lio.linear();
    if (!R.allFinite() || !(R.transpose() * R).isApprox(Eigen::Matrix3d::Identity(), 1e-9) ||
        std::abs(R.determinant() - 1.0) > 1e-9)
      throw std::runtime_error("Invalid rigid transform");
    lio_from_fcu_ = fcu_from_lio.inverse();
    ROS_INFO("T_fcu_lio xyz [%.4f %.4f %.4f], rpy rad [%.4f %.4f %.4f]",
             offset.x(), offset.y(), offset.z(), rpy.x(), rpy.y(), rpy.z());
  }

  ros::Subscriber odom_sub_, state_sub_;
  ros::Publisher vision_pub_;
  ros::Publisher diagnostics_pub_;
  ros::SteadyTimer diagnostics_timer_;
  std::string frame_id_ = "world";
  Eigen::Isometry3d lio_from_fcu_;
  double max_linear_speed_;
  double max_angular_speed_rad_;
  double max_message_age_;
  double vision_pose_timeout_sec_;
  static constexpr double kMaxFutureOffset = 0.1;

  ros::Time last_stamp_;
  Eigen::Vector3d last_position_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond last_orientation_ = Eigen::Quaterniond::Identity();
  ros::SteadyTime last_receive_time_;
  ros::SteadyTime last_publish_time_;
  std::deque<ros::SteadyTime> receive_times_;
  double nominal_input_frequency_ = 0.0;
  double last_delay_sec_ = 0.0;
  uint64_t received_count_ = 0;
  uint64_t published_count_ = 0;
  uint64_t dropped_invalid_count_ = 0;
  uint64_t dropped_timestamp_count_ = 0;
  uint64_t dropped_drift_count_ = 0;
  uint64_t previous_drift_count_ = 0;
  uint64_t previous_other_drops_ = 0;

  std::unique_ptr<SafetyMonitor> safety_;
  bool land_enabled_ = true;
  double worker_startup_timeout_ = 2.0;
  double land_service_timeout_ = 0.3;
  std::string land_service_name_;
  static constexpr double kLandRetryInterval = 0.5;
  std::mutex land_mutex_;
  LandingTask land_task_;
  BoundedProcess worker_;
  double next_worker_start_ = 0.0;
  std::string land_result_ = "not requested";
  ros::CallbackQueue watchdog_queue_;
  ros::SteadyTimer watchdog_timer_;
  ros::AsyncSpinner watchdog_spinner_{1, &watchdog_queue_};
};

static int runLandWorker(int argc, char** argv)
{
  const std::string service_name = argv[2];
  try {
    ros::init(argc, argv, "odom_to_mavros_land_worker_" + std::to_string(::getppid()),
              ros::init_options::NoRosout | ros::init_options::NoSigintHandler);
    ros::NodeHandle nh;
    auto client = nh.serviceClient<mavros_msgs::SetMode>(service_name);
    if (::send(STDIN_FILENO, "R", 1, MSG_NOSIGNAL) != 1) return 2;
    char command = 0;
    ssize_t count;
    do { count = ::read(STDIN_FILENO, &command, 1); } while (count < 0 && errno == EINTR);
    if (count != 1 || command != 'L') return 2;
    mavros_msgs::SetMode request;
    request.request.base_mode = 0;
    request.request.custom_mode = "AUTO.LAND";
    if (!client.call(request) || !request.response.mode_sent) return 2;
    // Exit status remains a fallback if delivery of the local receipt fails.
    ssize_t sent;
    do { sent = ::send(STDIN_FILENO, "S", 1, MSG_NOSIGNAL | MSG_DONTWAIT); }
    while (sent < 0 && errno == EINTR);
    return 0;
  } catch (const std::exception& error) {
    ROS_ERROR("LAND worker failed: %s", error.what());
    return 2;
  }
}

int main(int argc, char** argv)
{
  if (argc >= 3 && std::string(argv[1]) == "--land-service-worker")
    return runLandWorker(argc, argv);

  ros::init(argc, argv, "odom_to_mavros");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  try {
    LioToMavros node(nh, pnh);
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL("odom_to_mavros startup/runtime error: %s", error.what());
    return 1;
  }
  return 0;
}
