// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// A test-only probe that looks up the map->odom transform of glim_localization (tf_mode
// external_odom) the way a navigation stack does, with the real tf2 primitives, and reports what it
// measured. It runs on sim time next to the R2 node and a bag player (test_r2_tf_consumer.py).
//
// - odom->base: this probe broadcasts it at every /imu stamp. It is the ground truth of the
//   synthetic bag (traj_gt.txt, linearly interpolated) after a fixed offset, odom->base =
//   offset * ground truth, so map->odom is the inverse of the offset: not the identity.
// - Time-0 lookup: a 20 Hz timer transforms an identity pose in the base frame, stamped 0, to the
//   map frame with a timeout (tf2_ros::Buffer::transform). It records the failures and the lag, the
//   newest odom->base stamp minus the stamp of the result.
// - Message filter: a tf2_ros::MessageFilter targets the map frame with a tolerance and a timeout.
//   One PointStamped in the base frame is added per /points stamp; the probe records whether it
//   passed and how long it waited (steady clock).
//
// The counters and the samples go to a diagnostic_msgs/DiagnosticArray (one status) on
// ~/report. The samples are strings, one entry per call: "sim_time,kind,lag" for the lookups
// (kind o: result, f: failed, x: discarded because a new odom->base arrived during the call) and
// "stamp,p,wait" for each message that passed the filter (the Jazzy filter reports no drops, so a
// dropped message is a /points stamp with no entry). The probe does not decide anything; the test
// does.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "Eigen/Geometry"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace
{

struct GroundTruth
{
  double stamp;
  Eigen::Vector3d position;
  Eigen::Quaterniond orientation;
};

// TUM format: stamp x y z qx qy qz qw
std::vector<GroundTruth> read_tum(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open " + path);
  }
  std::vector<GroundTruth> rows;
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream in(line);
    GroundTruth row;
    double qx, qy, qz, qw;
    in >> row.stamp >> row.position.x() >> row.position.y() >> row.position.z() >> qx >> qy >> qz >>
    qw;
    if (!in) {
      throw std::runtime_error("bad line in " + path + ": " + line);
    }
    row.orientation = Eigen::Quaterniond(qw, qx, qy, qz).normalized();
    rows.push_back(row);
  }
  if (rows.size() < 2) {
    throw std::runtime_error("fewer than two poses in " + path);
  }
  return rows;
}

// Linear in the position, slerp in the rotation; held before the first and after the last row
Eigen::Isometry3d interpolate(const std::vector<GroundTruth> & rows, double stamp)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  const auto next = std::lower_bound(
    rows.begin(), rows.end(), stamp,
    [](const GroundTruth & row, double s) {return row.stamp < s;});
  if (next == rows.begin() || next == rows.end()) {
    const GroundTruth & edge = next == rows.begin() ? rows.front() : rows.back();
    pose.translation() = edge.position;
    pose.linear() = edge.orientation.toRotationMatrix();
    return pose;
  }
  const GroundTruth & a = *(next - 1);
  const GroundTruth & b = *next;
  const double r = (stamp - a.stamp) / (b.stamp - a.stamp);
  pose.translation() = a.position + r * (b.position - a.position);
  pose.linear() = a.orientation.slerp(r, b.orientation).toRotationMatrix();
  return pose;
}

geometry_msgs::msg::TransformStamped to_message(
  const Eigen::Isometry3d & pose, const builtin_interfaces::msg::Time & stamp,
  const std::string & parent, const std::string & child)
{
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = parent;
  msg.child_frame_id = child;
  msg.transform.translation.x = pose.translation().x();
  msg.transform.translation.y = pose.translation().y();
  msg.transform.translation.z = pose.translation().z();
  const Eigen::Quaterniond q(pose.rotation());
  msg.transform.rotation.x = q.x();
  msg.transform.rotation.y = q.y();
  msg.transform.rotation.z = q.z();
  msg.transform.rotation.w = q.w();
  return msg;
}

int64_t to_ns(const builtin_interfaces::msg::Time & t)
{
  return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
}

std::string number(double value)
{
  char text[48];
  std::snprintf(text, sizeof(text), "%.6f", value);
  return text;
}

class TfConsumerProbe : public rclcpp::Node
{
public:
  TfConsumerProbe()
  : rclcpp::Node("tf_consumer_probe"),
    buffer_(get_clock())
  {
    const std::string gt_path = declare_parameter<std::string>("gt_path", "");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    const double offset_x = declare_parameter<double>("offset_x", 1.0);
    const double offset_yaw_deg = declare_parameter<double>("offset_yaw_deg", 10.0);
    const double lookup_period = declare_parameter<double>("lookup_period", 0.05);
    const double lookup_timeout = declare_parameter<double>("lookup_timeout", 0.3);
    const double filter_tolerance = declare_parameter<double>("filter_tolerance", 0.05);
    const double filter_timeout = declare_parameter<double>("filter_timeout", 0.3);
    ground_truth_ = read_tum(gt_path);
    offset_ = Eigen::Isometry3d::Identity();
    offset_.translation() = Eigen::Vector3d(offset_x, 0.0, 0.0);
    offset_.linear() =
      Eigen::AngleAxisd(offset_yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    lookup_timeout_ = tf2::durationFromSec(lookup_timeout);

    // Timeouts of waitForTransform (the message filter) need a timer interface
    buffer_.setCreateTimerInterface(
      std::make_shared<tf2_ros::CreateTimerROS>(
        get_node_base_interface(), get_node_timers_interface()));
    listener_ = std::make_unique<tf2_ros::TransformListener>(buffer_);
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    filter_ = std::make_unique<tf2_ros::MessageFilter<geometry_msgs::msg::PointStamped>>(
      buffer_, map_frame_, 1000, get_node_logging_interface(), get_node_clock_interface(),
      std::chrono::nanoseconds(static_cast<int64_t>(filter_timeout * 1e9)));
    filter_->setTolerance(rclcpp::Duration::from_seconds(filter_tolerance));
    filter_->registerCallback(
      [this](const geometry_msgs::msg::PointStamped::ConstSharedPtr & message) {
        on_filter_result(message->header.stamp);
      });
    // The Jazzy filter has no failure callback (registerFailureCallback is compiled out): a
    // dropped message is one that is added and never passes; the test counts it from the stamps

    // Everything is reliable and deep: a lost message would be a measured effect that is not one
    group_io_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    group_lookup_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions io_options;
    io_options.callback_group = group_io_;
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu", rclcpp::QoS(10000).reliable(),
      [this](const sensor_msgs::msg::Imu::ConstSharedPtr msg) {on_imu(msg->header.stamp);},
      io_options);
    points_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/points", rclcpp::QoS(1000).reliable(),
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        on_points(msg->header.stamp);
      },
      io_options);
    lookup_timer_ = create_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(lookup_period)),
      [this]() {on_lookup_timer();}, group_lookup_);

    report_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "~/report", rclcpp::QoS(10).reliable());
    // A wall timer: the report must come out after the bag (and its /clock) has ended
    report_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {publish_report();});
  }

private:
  void on_imu(const builtin_interfaces::msg::Time & stamp)
  {
    const Eigen::Isometry3d odom_base =
      offset_ * interpolate(ground_truth_, rclcpp::Time(stamp).seconds());
    broadcaster_->sendTransform(to_message(odom_base, stamp, odom_frame_, base_frame_));
    std::lock_guard<std::mutex> lock(mutex_);
    ++imu_received_;
  }

  void on_points(const builtin_interfaces::msg::Time & stamp)
  {
    auto message = std::make_shared<geometry_msgs::msg::PointStamped>();
    message->header.stamp = stamp;
    message->header.frame_id = base_frame_;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++points_received_;
      added_[to_ns(stamp)] = std::chrono::steady_clock::now();
    }
    filter_->add(message);
  }

  void on_filter_result(const builtin_interfaces::msg::Time & stamp)
  {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = added_.find(to_ns(stamp));
    if (it == added_.end()) {
      return;
    }
    const double wait = std::chrono::duration<double>(now - it->second).count();
    added_.erase(it);
    filter_events_.push_back(
      number(rclcpp::Time(stamp).seconds()) + ",p," + number(wait));
  }

  rclcpp::Time newest_odom_base()
  {
    return rclcpp::Time(
      buffer_.lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero).header.stamp);
  }

  void on_lookup_timer()
  {
    const double sim_time = now().seconds();
    std::string entry = number(sim_time);
    try {
      geometry_msgs::msg::PoseStamped base_pose;
      base_pose.header.frame_id = base_frame_;
      base_pose.pose.orientation.w = 1.0;  // identity, stamp 0: the latest transform
      // A new odom->base during the call would move the newest stamp by one IMU period, so the
      // call is kept only when the newest stamp is the same before and after
      const rclcpp::Time newest_before = newest_odom_base();
      const auto result = buffer_.transform(base_pose, map_frame_, lookup_timeout_);
      const rclcpp::Time newest_after = newest_odom_base();
      if (newest_before != newest_after) {
        entry += ",x,0";
        std::lock_guard<std::mutex> lock(mutex_);
        ++lookup_calls_;
        lookup_samples_.push_back(entry);
        return;
      }
      entry += ",o," + number((newest_after - rclcpp::Time(result.header.stamp)).seconds());
      std::lock_guard<std::mutex> lock(mutex_);
      ++lookup_calls_;
      lookup_samples_.push_back(entry);
    } catch (const tf2::TransformException & e) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++lookup_calls_;
      ++lookup_failures_;
      lookup_samples_.push_back(entry + ",f,0");
    }
  }

  void publish_report()
  {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "tf_consumer_probe";
    status.hardware_id = "tf_consumer_probe";
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    const auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(kv);
      };
    const auto join = [](const std::vector<std::string> & items) {
        std::string joined;
        for (const auto & item : items) {
          joined += item + ";";
        }
        return joined;
      };
    {
      std::lock_guard<std::mutex> lock(mutex_);
      add("imu_received", std::to_string(imu_received_));
      add("points_received", std::to_string(points_received_));
      // Matched publishers, so that the test starts the bag only once the probe has matched it
      add("imu_publishers", std::to_string(imu_sub_->get_publisher_count()));
      add("points_publishers", std::to_string(points_sub_->get_publisher_count()));
      add("lookup_calls", std::to_string(lookup_calls_));
      add("lookup_failures", std::to_string(lookup_failures_));
      add("filter_pending", std::to_string(added_.size()));
      add("lookup_samples", join(lookup_samples_));
      add("filter_events", join(filter_events_));
    }
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    array.status.push_back(status);
    report_pub_->publish(array);
  }

  std::string map_frame_, odom_frame_, base_frame_;
  std::vector<GroundTruth> ground_truth_;
  Eigen::Isometry3d offset_;
  tf2::Duration lookup_timeout_;

  tf2_ros::Buffer buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  std::unique_ptr<tf2_ros::MessageFilter<geometry_msgs::msg::PointStamped>> filter_;

  rclcpp::CallbackGroup::SharedPtr group_io_, group_lookup_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr points_sub_;
  rclcpp::TimerBase::SharedPtr lookup_timer_, report_timer_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr report_pub_;

  std::mutex mutex_;
  int64_t imu_received_ = 0, points_received_ = 0, lookup_calls_ = 0, lookup_failures_ = 0;
  std::map<int64_t, std::chrono::steady_clock::time_point> added_;
  std::vector<std::string> lookup_samples_, filter_events_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TfConsumerProbe>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
