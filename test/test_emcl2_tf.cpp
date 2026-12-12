// Copyright 2026 emcl2_ros2 developers
// SPDX-FileCopyrightText: 2026 emcl2_ros2 developers
// SPDX-License-Identifier: LGPL-3.0-or-later
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU Lesser General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU Lesser General Public License for more details.
//
// You should have received a copy of the GNU Lesser General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include "emcl2/emcl2_node.hpp"

namespace emcl2
{
using namespace std::chrono_literals;

namespace
{
// Stops the cleanup that nav2_util::LifecycleNode runs from the pre-shutdown
// callback, to reproduce destroying the node in an already shut down context.
class NoPreshutdownEMcl2Node : public EMcl2Node
{
public:
  using EMcl2Node::EMcl2Node;

  void on_rcl_preshutdown() override {}
};
}  // namespace

enum class Teardown
{
  CleanUp,
  DestroyActive,
  DestroyAfterShutdown,
};

class Emcl2TfTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
  }

  void TearDown() override
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  // Queues scans in the tf2 MessageFilter for a transform that never comes,
  // delivers the map twice, then optionally cleans up before the node is
  // destroyed with the scans still pending, optionally after the context was
  // shut down.
  void runWithScansPending(Teardown teardown);
};

void Emcl2TfTest::runWithScansPending(Teardown teardown)
{
  const auto options = rclcpp::NodeOptions()
    .arguments({
      "--ros-args", "-r", "__ns:=/emcl2_tf_test", "-r", "/tf_static:=tf_static", "-r", "/tf:=tf"})
    .parameter_overrides({
      rclcpp::Parameter("bond_heartbeat_period", 0.0),
      // Keep the scans queued for the whole test rather than relying on the
      // filter's transform requests never timing out.
      rclcpp::Parameter("transform_tolerance", 30.0)});
  std::shared_ptr<EMcl2Node> node;
  if (teardown == Teardown::DestroyAfterShutdown) {
    node = std::make_shared<NoPreshutdownEMcl2Node>(options);
  } else {
    node = std::make_shared<EMcl2Node>(options);
  }
  auto probe = std::make_shared<rclcpp::Node>("probe", "/emcl2_tf_test");
  auto map_pub = probe->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "map", rclcpp::QoS(1).transient_local());
  auto scan_pub = probe->create_publisher<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(probe);
  const auto spin_for = [&executor](auto duration) {
      const auto end = std::chrono::steady_clock::now() + duration;
      while (std::chrono::steady_clock::now() < end) {
        executor.spin_some();
        std::this_thread::sleep_for(5ms);
      }
    };
  const auto spin_until = [&executor](auto ready, auto timeout) {
      const auto end = std::chrono::steady_clock::now() + timeout;
      while (!ready() && std::chrono::steady_clock::now() < end) {
        executor.spin_some();
        std::this_thread::sleep_for(5ms);
      }
      return ready();
    };

  ASSERT_EQ(node->configure().label(), "inactive");
  ASSERT_EQ(node->activate().label(), "active");
  ASSERT_TRUE(spin_until([&]() {
      return map_pub->get_subscription_count() == 1 && scan_pub->get_subscription_count() == 1;
    }, 5s));

  // No transform for this frame is ever published, so the scans stay queued.
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "laser_without_tf";
  scan.range_max = 10.0;
  scan.ranges = {1.0F};
  for (int i = 0; i < 5; ++i) {
    scan.header.stamp = probe->now();
    scan_pub->publish(scan);
    spin_for(20ms);
  }
  spin_for(200ms);

  nav_msgs::msg::OccupancyGrid map;
  map.info.resolution = 0.1;
  map.info.width = map.info.height = 20;
  map.info.origin.orientation.w = 1.0;
  map.data.resize(400, 0);
  map.data.front() = 100;
  map_pub->publish(map);
  spin_for(500ms);
  EXPECT_EQ(node->get_current_state().label(), "active");

  // A second map only rebuilds the likelihood field.
  map_pub->publish(map);
  spin_for(200ms);
  EXPECT_EQ(node->get_current_state().label(), "active");

  scan.header.stamp = probe->now();
  scan_pub->publish(scan);
  spin_for(50ms);
  if (teardown == Teardown::CleanUp) {
    EXPECT_EQ(node->deactivate().label(), "inactive");
    EXPECT_EQ(node->cleanup().label(), "unconfigured");
  } else if (teardown == Teardown::DestroyAfterShutdown) {
    ASSERT_TRUE(rclcpp::shutdown());
    EXPECT_FALSE(rclcpp::ok());
  }
}

// The scans must not outlive the tf buffer they wait on when the first map
// arrives, nor when the node is cleaned up.
TEST_F(Emcl2TfTest, first_map_with_scans_pending_in_filter)
{
  runWithScansPending(Teardown::CleanUp);
}

// Destroying an active node runs no cleanup, so the destructor alone has to
// release the filter before the buffer.
TEST_F(Emcl2TfTest, destroy_active_node_with_scans_pending_in_filter)
{
  runWithScansPending(Teardown::DestroyActive);
}

TEST_F(Emcl2TfTest, expired_scan_is_dropped_and_fresh_scan_is_processed)
{
  // Keep the global /tf and /tf_static so a listener that runs on its own
  // node receives the transforms as well, and use frames nothing else
  // publishes.
  const auto options = rclcpp::NodeOptions()
    .arguments({"--ros-args", "-r", "__ns:=/emcl2_tf_test"})
    .parameter_overrides({
      rclcpp::Parameter("transform_tolerance", 0.2),
      rclcpp::Parameter("bond_heartbeat_period", 0.0),
      rclcpp::Parameter("global_frame_id", "emcl2_tf_test_map"),
      rclcpp::Parameter("odom_frame_id", "emcl2_tf_test_odom"),
      rclcpp::Parameter("footprint_frame_id", "emcl2_tf_test_footprint"),
      rclcpp::Parameter("base_frame_id", "emcl2_tf_test_base")});
  auto node = std::make_shared<EMcl2Node>(options);
  auto probe = std::make_shared<rclcpp::Node>("probe", "/emcl2_tf_test");
  auto map_pub = probe->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "map", rclcpp::QoS(1).transient_local());
  auto scan_pub = probe->create_publisher<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::SensorDataQoS());
  auto tf_pub = probe->create_publisher<tf2_msgs::msg::TFMessage>(
    "/tf_static", tf2_ros::StaticBroadcasterQoS());
  std::vector<rclcpp::Time> estimates;
  std::vector<rclcpp::Time> pose_stamps;
  auto pose_sub = probe->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "mcl_pose", 2,
    [&pose_stamps](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
      pose_stamps.emplace_back(message->header.stamp);
    });
  auto estimate_sub = probe->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", tf2_ros::DynamicListenerQoS(),
    [&estimates](tf2_msgs::msg::TFMessage::ConstSharedPtr message) {
      for (const auto & transform : message->transforms) {
        if (transform.header.frame_id == "emcl2_tf_test_map") {
          estimates.emplace_back(transform.header.stamp);
        }
      }
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(probe);
  const auto spin_until = [&executor](auto ready, auto timeout) {
      const auto end = std::chrono::steady_clock::now() + timeout;
      while (!ready() && std::chrono::steady_clock::now() < end) {
        executor.spin_some();
        std::this_thread::sleep_for(5ms);
      }
      return ready();
    };

  ASSERT_EQ(node->configure().label(), "inactive");
  ASSERT_EQ(node->activate().label(), "active");
  ASSERT_TRUE(spin_until([&]() {
      return map_pub->get_subscription_count() == 1 && scan_pub->get_subscription_count() == 1 &&
             tf_pub->get_subscription_count() == 1 && estimate_sub->get_publisher_count() == 1 &&
             pose_sub->get_publisher_count() == 1;
    }, 5s));

  nav_msgs::msg::OccupancyGrid map;
  map.info.resolution = 0.1;
  map.info.width = map.info.height = 20;
  map.info.origin.orientation.w = 1.0;
  map.data.resize(400, 0);
  map.data.front() = 100;
  map_pub->publish(map);

  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "emcl2_tf_test_base";
  scan.range_max = 10.0;
  scan.ranges = {1.0F};
  const auto expired_stamp = probe->now();
  scan.header.stamp = expired_stamp;
  scan_pub->publish(scan);
  // Leave the scan waiting longer than transform_tolerance before releasing TF.
  EXPECT_FALSE(spin_until([&]() {return !estimates.empty();}, 1s));

  geometry_msgs::msg::TransformStamped odom;
  odom.header.frame_id = "emcl2_tf_test_odom";
  odom.child_frame_id = "emcl2_tf_test_footprint";
  odom.transform.rotation.w = 1.0;
  auto base = odom;
  base.header.frame_id = odom.child_frame_id;
  base.child_frame_id = scan.header.frame_id;
  tf2_msgs::msg::TFMessage transforms;
  transforms.transforms = {odom, base};
  tf_pub->publish(transforms);

  const auto fresh_stamp = probe->now();
  scan.header.stamp = fresh_stamp;
  scan_pub->publish(scan);
  const auto tolerance = rclcpp::Duration(200ms);
  ASSERT_TRUE(spin_until([&]() {
      return std::find(estimates.begin(), estimates.end(), fresh_stamp + tolerance) !=
             estimates.end() && !pose_stamps.empty();
    }, 5s));
  EXPECT_EQ(std::count(estimates.begin(), estimates.end(), expired_stamp + tolerance), 0);
  ASSERT_EQ(pose_stamps.size(), 1u);
  EXPECT_EQ(pose_stamps.front(), fresh_stamp);

  // Leave another scan waiting for a nonexistent frame while shutting down.
  scan.header.frame_id = "unknown_laser";
  scan_pub->publish(scan);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(node->shutdown().label(), "finalized");
}

TEST_F(Emcl2TfTest, map_to_odom_is_not_broadcast_when_tf_broadcast_is_false)
{
  const auto options = rclcpp::NodeOptions()
    .arguments({"--ros-args", "-r", "__ns:=/emcl2_tf_test"})
    .parameter_overrides({
      rclcpp::Parameter("transform_tolerance", 0.2),
      rclcpp::Parameter("tf_broadcast", false),
      rclcpp::Parameter("bond_heartbeat_period", 0.0),
      rclcpp::Parameter("global_frame_id", "emcl2_no_tf_map"),
      rclcpp::Parameter("odom_frame_id", "emcl2_no_tf_odom"),
      rclcpp::Parameter("footprint_frame_id", "emcl2_no_tf_footprint"),
      rclcpp::Parameter("base_frame_id", "emcl2_no_tf_base")});
  auto node = std::make_shared<EMcl2Node>(options);
  auto probe = std::make_shared<rclcpp::Node>("probe", "/emcl2_tf_test");
  auto map_pub = probe->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "map", rclcpp::QoS(1).transient_local());
  auto scan_pub = probe->create_publisher<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::SensorDataQoS());
  auto tf_pub = probe->create_publisher<tf2_msgs::msg::TFMessage>(
    "/tf_static", tf2_ros::StaticBroadcasterQoS());
  std::vector<rclcpp::Time> estimates;
  std::vector<rclcpp::Time> pose_stamps;
  auto pose_sub = probe->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "mcl_pose", 2,
    [&pose_stamps](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
      pose_stamps.emplace_back(message->header.stamp);
    });
  auto estimate_sub = probe->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", tf2_ros::DynamicListenerQoS(),
    [&estimates](tf2_msgs::msg::TFMessage::ConstSharedPtr message) {
      for (const auto & transform : message->transforms) {
        if (transform.header.frame_id == "emcl2_no_tf_map") {
          estimates.emplace_back(transform.header.stamp);
        }
      }
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(probe);
  const auto spin_until = [&executor](auto ready, auto timeout) {
      const auto end = std::chrono::steady_clock::now() + timeout;
      while (!ready() && std::chrono::steady_clock::now() < end) {
        executor.spin_some();
        std::this_thread::sleep_for(5ms);
      }
      return ready();
    };

  ASSERT_EQ(node->configure().label(), "inactive");
  ASSERT_EQ(node->activate().label(), "active");
  ASSERT_TRUE(spin_until([&]() {
      return map_pub->get_subscription_count() == 1 && scan_pub->get_subscription_count() == 1 &&
             tf_pub->get_subscription_count() == 1 && estimate_sub->get_publisher_count() == 1 &&
             pose_sub->get_publisher_count() == 1;
    }, 5s));

  geometry_msgs::msg::TransformStamped odom;
  odom.header.frame_id = "emcl2_no_tf_odom";
  odom.child_frame_id = "emcl2_no_tf_footprint";
  odom.transform.rotation.w = 1.0;
  auto base = odom;
  base.header.frame_id = odom.child_frame_id;
  base.child_frame_id = "emcl2_no_tf_base";
  tf2_msgs::msg::TFMessage transforms;
  transforms.transforms = {odom, base};
  tf_pub->publish(transforms);

  nav_msgs::msg::OccupancyGrid map;
  map.info.resolution = 0.1;
  map.info.width = map.info.height = 20;
  map.info.origin.orientation.w = 1.0;
  map.data.resize(400, 0);
  map.data.front() = 100;
  map_pub->publish(map);

  // A scan is only processed once the map has initialised the filter and the
  // listener has the transforms, so give both time to arrive first.
  const auto settle_end = std::chrono::steady_clock::now() + 1s;
  while (std::chrono::steady_clock::now() < settle_end) {
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }

  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = base.child_frame_id;
  scan.range_max = 10.0;
  scan.ranges = {1.0F};
  const auto scan_stamp = probe->now();
  scan.header.stamp = scan_stamp;
  scan_pub->publish(scan);

  // The pose arrives once the scan has been processed; the transform
  // must not follow it.
  ASSERT_TRUE(spin_until([&]() {return !pose_stamps.empty();}, 5s));
  EXPECT_FALSE(spin_until([&]() {return !estimates.empty();}, 300ms));
  EXPECT_TRUE(estimates.empty());
  ASSERT_EQ(pose_stamps.size(), 1u);
  EXPECT_EQ(pose_stamps.front(), scan_stamp);

  EXPECT_EQ(node->shutdown().label(), "finalized");
}

TEST_F(Emcl2TfTest, can_immediately_clean_up_and_reconfigure)
{
  auto node = std::make_shared<EMcl2Node>();
  for (int attempt = 0; attempt < 10; ++attempt) {
    ASSERT_EQ(node->configure().label(), "inactive");
    ASSERT_EQ(node->cleanup().label(), "unconfigured");
  }

  // The component can also be dropped while configured.
  ASSERT_EQ(node->configure().label(), "inactive");
  node.reset();
}

// With the pre-shutdown cleanup stopped, the destructor runs with the tf thread
// still joinable and the context already shut down.
TEST_F(Emcl2TfTest, destroy_active_node_after_shutdown_with_scans_pending_in_filter)
{
  runWithScansPending(Teardown::DestroyAfterShutdown);
}
}  // namespace emcl2
