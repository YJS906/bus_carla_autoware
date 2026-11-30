// Copyright 2023 Tier IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/path_optimizer/node.hpp"
#include "autoware/path_optimizer/utils/geometry_utils.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware/planning_test_manager/autoware_planning_test_manager.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>

#include <gtest/gtest.h>
#include <rcl_interfaces/msg/log.hpp>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

TEST(DrivableFootprintTest, ConcaveBoundaryAndOutsideContainment)
{
  const auto vehicle = autoware::vehicle_info_utils::createVehicleInfo(
    0.5, 0.3, 7.0, 3.0, 2.0, 1.0, 0.5, 0.5, 4.0, 1.0);
  const auto point = [](double x, double y) {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    return p;
  };
  const std::vector<geometry_msgs::msg::Point> left{
    point(-20.0, 3.0), point(0.0, 3.0), point(5.0, 1.0),
    point(9.0, 3.0), point(30.0, 3.0)};
  const std::vector<geometry_msgs::msg::Point> right{
    point(-20.0, -3.0), point(30.0, -3.0)};
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  using autoware::path_optimizer::geometry_utils::isOutsideDrivableAreaFromRectangleFootprint;
  // Four corners fit, but a concave boundary intersects the bus's side.
  EXPECT_FALSE(isOutsideDrivableAreaFromRectangleFootprint(pose, left, right, vehicle, false));
  EXPECT_TRUE(isOutsideDrivableAreaFromRectangleFootprint(pose, left, right, vehicle, true));
  // A wholly outside body does not cross either boundary. Containment is still required.
  pose.position.y = 10.0;
  EXPECT_TRUE(isOutsideDrivableAreaFromRectangleFootprint(pose, left, right, vehicle, true));
  pose.position.x = 15.0;
  pose.position.y = 0.0;
  EXPECT_FALSE(isOutsideDrivableAreaFromRectangleFootprint(pose, left, right, vehicle, true));
}

TEST(PlanningModuleInterfaceTest, NodeTestWithExceptionTrajectory)
{
  rclcpp::init(0, nullptr);

  auto test_manager =
    std::make_shared<autoware::planning_test_manager::PlanningInterfaceTestManager>();

  auto node_options = rclcpp::NodeOptions{};

  const auto autoware_test_utils_dir =
    ament_index_cpp::get_package_share_directory("autoware_test_utils");
  const auto path_optimizer_dir =
    ament_index_cpp::get_package_share_directory("autoware_path_optimizer");

  node_options.arguments(
    {"--ros-args", "--params-file",
     autoware_test_utils_dir + "/config/test_vehicle_info.param.yaml", "--params-file",
     autoware_test_utils_dir + "/config/test_common.param.yaml", "--params-file",
     autoware_test_utils_dir + "/config/test_nearest_search.param.yaml", "--params-file",
     path_optimizer_dir + "/config/path_optimizer.param.yaml"});

  auto test_target_node = std::make_shared<autoware::path_optimizer::PathOptimizer>(node_options);

  // publish necessary topics from test_manager
  test_manager->publishInput(
    test_target_node, "path_optimizer/input/odometry", autoware::test_utils::makeOdometry());

  // set subscriber with topic name: path_optimizer → test_node_
  test_manager->subscribeOutput<autoware_planning_msgs::msg::Trajectory>(
    "path_optimizer/output/path");

  const std::string input_trajectory_topic = "path_optimizer/input/path";

  // test with normal trajectory
  ASSERT_NO_THROW_WITH_ERROR_MSG(
    test_manager->testWithNormalPath(test_target_node, input_trajectory_topic));

  EXPECT_GE(test_manager->getReceivedTopicNum(), 1);

  // test with trajectory with empty/one point/overlapping point
  ASSERT_NO_THROW_WITH_ERROR_MSG(
    test_manager->testWithAbnormalPath(test_target_node, input_trajectory_topic));

  rclcpp::shutdown();
}

TEST(PlanningModuleInterfaceTest, CachedGeometryUsesCurrentVelocityAndBounds)
{
  rclcpp::init(0, nullptr);
  const auto test_dir = ament_index_cpp::get_package_share_directory("autoware_test_utils");
  const auto package = ament_index_cpp::get_package_share_directory("autoware_path_optimizer");
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", test_dir + "/config/test_vehicle_info.param.yaml",
    "--params-file", test_dir + "/config/test_common.param.yaml", "--params-file",
    test_dir + "/config/test_nearest_search.param.yaml", "--params-file",
    package + "/config/path_optimizer.param.yaml"});
  options.parameter_overrides({{"mpt.use_acados", false}, {"replan.max_delta_time_sec", 1000.0},
    {"option.enable_outside_drivable_area_stop", true},
    {"option.use_footprint_polygon_for_outside_drivable_area_check", true}});
  auto target = std::make_shared<autoware::path_optimizer::PathOptimizer>(options);
  auto io = std::make_shared<rclcpp::Node>("cached_geometry_test");
  auto path_pub = io->create_publisher<autoware_planning_msgs::msg::Path>(
    "/path_optimizer/input/path", 1);
  auto odom_pub = io->create_publisher<nav_msgs::msg::Odometry>(
    "/path_optimizer/input/odometry", 1);
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr output;
  builtin_interfaces::msg::Time expected_stamp;
  auto sub = io->create_subscription<autoware_planning_msgs::msg::Trajectory>(
    "/path_optimizer/output/path", 1, [&](autoware_planning_msgs::msg::Trajectory::ConstSharedPtr message) {
      if (message->header.stamp == expected_stamp) output = message;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(target);
  executor.add_node(io);
  nav_msgs::msg::Odometry odom;
  odom.pose.pose.orientation.w = 1.0;
  autoware_planning_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int x = -40; x <= 140; ++x) {
    autoware_planning_msgs::msg::PathPoint point;
    point.pose.position.x = x;
    point.pose.orientation.w = 1.0;
    point.longitudinal_velocity_mps = 2.0;
    path.points.push_back(point);
    auto bound = point.pose.position;
    bound.y = 10.0;
    path.left_bound.push_back(bound);
    bound.y = -10.0;
    path.right_bound.push_back(bound);
  }
  const auto publish = [&]() {
    output.reset();
    path.header.stamp = io->now();
    expected_stamp = path.header.stamp;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!output && std::chrono::steady_clock::now() < deadline) {
      odom.header.stamp = io->now();
      odom_pub->publish(odom);
      executor.spin_some();
      path_pub->publish(path);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(output);
  };
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 2.0);
  for (auto & point : path.points) point.longitudinal_velocity_mps = 0.0;
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 0.0);
  for (auto & point : path.points) point.longitudinal_velocity_mps = 1.0;
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 1.0);
  for (auto & point : path.left_bound) point.y = 0.1;
  for (auto & point : path.right_bound) point.y = -0.1;
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) {
    if (point.pose.position.x >= 0.0) {
      EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 0.0);
    }
  }
  // Reproduce the timeout fallback after a changed reference cannot be solved.
  // The previous valid path must remain the controller reference, with a stop;
  // jumping laterally to the unoptimized input is not a recovery.
  for (auto & point : path.left_bound) point.y = 10.0;
  for (auto & point : path.right_bound) point.y = -10.0;
  target->set_parameters({rclcpp::Parameter("replan.max_delta_time_sec", 0.3),
    rclcpp::Parameter("mpt.collision_free_constraints.option.hard_footprint_constraint", true),
    rclcpp::Parameter("option.enable_drivable_area_recovery", false)});
  // Parameter changes deliberately clear optimization history; establish a
  // fresh valid path before making the current physical corridor infeasible.
  std::this_thread::sleep_for(std::chrono::milliseconds(350));
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 1.0);
  for (auto & point : path.points) point.pose.position.y = 0.7;
  for (auto & point : path.left_bound) point.y = 0.4;
  for (auto & point : path.right_bound) point.y = -0.4;
  std::this_thread::sleep_for(std::chrono::milliseconds(350));
  publish();
  std::this_thread::sleep_for(std::chrono::milliseconds(3200));
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) {
    if (point.pose.position.x >= 0.0 && point.pose.position.x <= 30.0) {
      EXPECT_NEAR(point.pose.position.y, 0.0, 0.01);
      EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 0.0);
    }
  }
  // A newly clear corridor still needs a fresh successful solve; a cache hit
  // must not clear the failure and republish an old positive velocity.
  for (auto & point : path.left_bound) point.y = 10.0;
  for (auto & point : path.right_bound) point.y = -10.0;
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) {
    if (point.pose.position.x >= 0.0 && point.pose.position.x <= 30.0) {
      EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 0.0);
    }
  }
  executor.remove_node(target);
  executor.remove_node(io);
  rclcpp::shutdown();
}

TEST(PlanningModuleInterfaceTest, SustainedOptimizerFailureRetriesOnlyOnceAfterSettledStop)
{
  rclcpp::init(0, nullptr);
  const auto test_dir = ament_index_cpp::get_package_share_directory("autoware_test_utils");
  const auto package = ament_index_cpp::get_package_share_directory("autoware_path_optimizer");
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", test_dir + "/config/test_vehicle_info.param.yaml",
    "--params-file", test_dir + "/config/test_common.param.yaml", "--params-file",
    test_dir + "/config/test_nearest_search.param.yaml", "--params-file",
    package + "/config/path_optimizer.param.yaml"});
  // Force a real unsuccessful solve in an otherwise wide corridor. This is a
  // numerical-failure fixture, not a claimed reproduction of the missing
  // pre-failure history from the Town05 1416 m stop.
  options.parameter_overrides({{"mpt.use_acados", false},
    {"mpt.option.fix_ego_kinematic_state", true}, {"mpt.solver.max_iterations", 1},
    {"mpt.collision_free_constraints.option.hard_footprint_constraint", true},
    {"option.enable_drivable_area_recovery", true},
    {"option.enable_outside_drivable_area_stop", true},
    {"option.use_footprint_polygon_for_outside_drivable_area_check", true}});
  auto target = std::make_shared<autoware::path_optimizer::PathOptimizer>(options);
  EXPECT_EQ(target->get_parameter("mpt.solver.max_iterations").as_int(), 1);
  auto io = std::make_shared<rclcpp::Node>("optimizer_failure_recovery_test");
  auto path_pub = io->create_publisher<autoware_planning_msgs::msg::Path>(
    "/path_optimizer/input/path", 1);
  auto odom_pub = io->create_publisher<nav_msgs::msg::Odometry>(
    "/path_optimizer/input/odometry", 1);
  size_t outputs = 0;
  size_t cold_retries = 0;
  auto log_sub = io->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", rclcpp::RosoutQoS(), [&](const rcl_interfaces::msg::Log & log) {
      if (log.name == "path_optimizer" && log.msg.find("cold optimization") != std::string::npos) {
        ++cold_retries;
      }
      if (log.name == "path_optimizer" && log.msg.find("Cold optimization") != std::string::npos) {
        ++cold_retries;
      }
    });
  auto sub = io->create_subscription<autoware_planning_msgs::msg::Trajectory>(
    "/path_optimizer/output/path", 1, [&](const autoware_planning_msgs::msg::Trajectory & message) {
      ++outputs;
      for (const auto & point : message.points) {
        // A cold retry of a still-unsolved problem must never authorize motion.
        EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 0.0);
      }
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(target);
  executor.add_node(io);
  nav_msgs::msg::Odometry odom;
  odom.pose.pose.orientation.w = 1.0;
  autoware_planning_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int x = -40; x <= 140; ++x) {
    autoware_planning_msgs::msg::PathPoint point;
    point.pose.position.x = x;
    point.pose.position.y = 1.0;
    point.pose.orientation.w = 1.0;
    point.longitudinal_velocity_mps = 2.0;
    path.points.push_back(point);
    auto bound = point.pose.position;
    bound.y = 10.0;
    path.left_bound.push_back(bound);
    bound.y = -10.0;
    path.right_bound.push_back(bound);
  }
  const auto publish_for = [&](double seconds, double speed) {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < deadline) {
      path.header.stamp = io->now();
      odom.header.stamp = path.header.stamp;
      odom.twist.twist.linear.x = speed;
      odom_pub->publish(odom);
      executor.spin_some();
      path_pub->publish(path);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    executor.spin_some();
  };
  publish_for(4.0, 0.5);
  EXPECT_GT(outputs, 0U);
  EXPECT_EQ(cold_retries, 0U);  // No reset under a moving vehicle.
  publish_for(1.6, 0.0);
  EXPECT_EQ(cold_retries, 1U);  // No boundary stop was required to trigger it.
  publish_for(1.5, 0.0);
  EXPECT_EQ(cold_retries, 1U);  // A persistent failure cannot cause a retry loop.
  executor.remove_node(target);
  executor.remove_node(io);
  rclcpp::shutdown();
}

TEST(PlanningModuleInterfaceTest, ReleasedStopRequiresValidatedExtensionDuringCacheInterval)
{
  rclcpp::init(0, nullptr);
  const auto test_dir = ament_index_cpp::get_package_share_directory("autoware_test_utils");
  const auto package = ament_index_cpp::get_package_share_directory("autoware_path_optimizer");
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", test_dir + "/config/test_vehicle_info.param.yaml",
    "--params-file", test_dir + "/config/test_common.param.yaml", "--params-file",
    test_dir + "/config/test_nearest_search.param.yaml", "--params-file",
    package + "/config/path_optimizer.param.yaml"});
  options.parameter_overrides({{"mpt.use_acados", false}, {"replan.max_delta_time_sec", 1000.0},
    {"mpt.option.optimize_up_to_input_stop", true},
    {"mpt.collision_free_constraints.option.hard_footprint_constraint", true},
    {"option.enable_drivable_area_recovery", false},
    {"option.enable_outside_drivable_area_stop", true},
    {"option.use_footprint_polygon_for_outside_drivable_area_check", true}});
  auto target = std::make_shared<autoware::path_optimizer::PathOptimizer>(options);
  auto io = std::make_shared<rclcpp::Node>("input_stop_release_test");
  auto path_pub = io->create_publisher<autoware_planning_msgs::msg::Path>(
    "/path_optimizer/input/path", 1);
  auto odom_pub = io->create_publisher<nav_msgs::msg::Odometry>(
    "/path_optimizer/input/odometry", 1);
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr output;
  builtin_interfaces::msg::Time expected_stamp;
  auto sub = io->create_subscription<autoware_planning_msgs::msg::Trajectory>(
    "/path_optimizer/output/path", 1, [&](autoware_planning_msgs::msg::Trajectory::ConstSharedPtr message) {
      if (message->header.stamp == expected_stamp) output = message;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(target);
  executor.add_node(io);
  nav_msgs::msg::Odometry odom;
  odom.pose.pose.orientation.w = 1.0;
  autoware_planning_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int x = -40; x <= 140; ++x) {
    autoware_planning_msgs::msg::PathPoint point;
    point.pose.position.x = x;
    point.pose.orientation.w = 1.0;
    point.longitudinal_velocity_mps = x < 30 ? 2.0 : 0.0;
    path.points.push_back(point);
    auto bound = point.pose.position;
    bound.y = x < 45 ? 10.0 : 0.4;
    path.left_bound.push_back(bound);
    bound.y *= -1.0;
    path.right_bound.push_back(bound);
  }
  const auto publish = [&]() {
    output.reset();
    path.header.stamp = io->now();
    expected_stamp = path.header.stamp;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!output && std::chrono::steady_clock::now() < deadline) {
      odom.header.stamp = io->now();
      odom_pub->publish(odom);
      executor.spin_some();
      path_pub->publish(path);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(output);
  };
  const auto expect_stop_at_thirty = [&]() {
    EXPECT_NEAR(output->points.back().pose.position.x, 30.0, 0.05);
    bool stopped = false;
    for (const auto & point : output->points) {
      if (point.pose.position.x < 0.0) continue;
      if (!stopped && point.longitudinal_velocity_mps == 0.0) {
        EXPECT_NEAR(point.pose.position.x, 30.0, 0.05);
        stopped = true;
      }
      if (stopped) {
        EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 0.0);
      }
    }
    EXPECT_TRUE(stopped);
  };
  publish();
  ASSERT_TRUE(output);
  expect_stop_at_thirty();
  // The signal releases within the normal cache interval, while the future
  // corridor is still too narrow. It must not reopen the unoptimized extension.
  for (auto & point : path.points) point.longitudinal_velocity_mps = 2.0;
  publish();
  ASSERT_TRUE(output);
  expect_stop_at_thirty();
  // A current successful solve must be requested immediately when the corridor
  // clears, even though the usual 1000-second replan interval has not elapsed.
  for (auto & point : path.left_bound) point.y = 10.0;
  for (auto & point : path.right_bound) point.y = -10.0;
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) {
    if (point.pose.position.x >= 0.0 && point.pose.position.x <= 60.0) {
      EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 2.0);
    }
  }
  executor.remove_node(target);
  executor.remove_node(io);
  rclcpp::shutdown();
}

TEST(PlanningModuleInterfaceTest, ChangedBoundaryRequiresValidatedPathDuringCacheInterval)
{
  rclcpp::init(0, nullptr);
  const auto test_dir = ament_index_cpp::get_package_share_directory("autoware_test_utils");
  const auto package = ament_index_cpp::get_package_share_directory("autoware_path_optimizer");
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", test_dir + "/config/test_vehicle_info.param.yaml",
    "--params-file", test_dir + "/config/test_common.param.yaml", "--params-file",
    test_dir + "/config/test_nearest_search.param.yaml", "--params-file",
    package + "/config/path_optimizer.param.yaml"});
  options.parameter_overrides({{"mpt.use_acados", false}, {"replan.max_delta_time_sec", 1000.0},
    {"mpt.option.refine_until_footprint_valid", true},
    {"mpt.collision_free_constraints.option.hard_footprint_constraint", true},
    {"option.enable_drivable_area_recovery", false},
    {"option.enable_outside_drivable_area_stop", true},
    {"option.use_footprint_polygon_for_outside_drivable_area_check", true}});
  auto target = std::make_shared<autoware::path_optimizer::PathOptimizer>(options);
  auto io = std::make_shared<rclcpp::Node>("changed_boundary_cache_test");
  auto path_pub = io->create_publisher<autoware_planning_msgs::msg::Path>(
    "/path_optimizer/input/path", 1);
  auto odom_pub = io->create_publisher<nav_msgs::msg::Odometry>(
    "/path_optimizer/input/odometry", 1);
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr output;
  builtin_interfaces::msg::Time expected_stamp;
  auto sub = io->create_subscription<autoware_planning_msgs::msg::Trajectory>(
    "/path_optimizer/output/path", 1, [&](autoware_planning_msgs::msg::Trajectory::ConstSharedPtr message) {
      if (message->header.stamp == expected_stamp) output = message;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(target);
  executor.add_node(io);
  nav_msgs::msg::Odometry odom;
  odom.pose.pose.orientation.w = 1.0;
  autoware_planning_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int x = -40; x <= 140; ++x) {
    autoware_planning_msgs::msg::PathPoint point;
    point.pose.position.x = x;
    point.pose.orientation.w = 1.0;
    point.longitudinal_velocity_mps = 2.0;
    path.points.push_back(point);
    auto bound = point.pose.position;
    bound.y = 10.0;
    path.left_bound.push_back(bound);
    bound.y *= -1.0;
    path.right_bound.push_back(bound);
  }
  const auto publish = [&]() {
    output.reset();
    path.header.stamp = io->now();
    expected_stamp = path.header.stamp;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!output && std::chrono::steady_clock::now() < deadline) {
      odom.header.stamp = io->now();
      odom_pub->publish(odom);
      executor.spin_some();
      path_pub->publish(path);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(output);
  };
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) {
    EXPECT_NEAR(point.pose.position.y, 0.0, 0.01);
    EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 2.0);
  }
  // The lane reference and ego do not change, but a current boundary now
  // excludes the old path farther ahead. A feasible path exists on the right.
  // The normal 1000-second cache interval must not turn this into a stale-path
  // stop when a fresh full-body solve can safely preserve forward motion.
  for (auto & point : path.left_bound) {
    if (point.x >= 35.0) point.y = 0.3;
  }
  publish();
  ASSERT_TRUE(output);
  bool shifted = false;
  for (const auto & point : output->points) {
    if (point.pose.position.x >= 0.0 && point.pose.position.x <= 60.0) {
      EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 2.0);
    }
    if (point.pose.position.x >= 40.0 && point.pose.position.x <= 50.0 &&
        point.pose.position.y < -0.5) shifted = true;
  }
  EXPECT_TRUE(shifted);
  // An actually impassable current corridor must still stop the vehicle.
  for (auto & point : path.left_bound) point.y = 0.1;
  for (auto & point : path.right_bound) point.y = -0.1;
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) {
    if (point.pose.position.x >= 0.0) {
      EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 0.0);
    }
  }
  executor.remove_node(target);
  executor.remove_node(io);
  rclcpp::shutdown();
}

TEST(PlanningModuleInterfaceTest, FutureBlockedCorridorKeepsFreshStoppingPath)
{
  rclcpp::init(0, nullptr);
  const auto test_dir = ament_index_cpp::get_package_share_directory("autoware_test_utils");
  const auto package = ament_index_cpp::get_package_share_directory("autoware_path_optimizer");
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", test_dir + "/config/test_vehicle_info.param.yaml",
    "--params-file", test_dir + "/config/test_common.param.yaml", "--params-file",
    test_dir + "/config/test_nearest_search.param.yaml", "--params-file",
    package + "/config/path_optimizer.param.yaml"});
  options.parameter_overrides({{"option.debug.enable_debug_info", true},
    {"mpt.collision_free_constraints.vehicle_circles.method", "fitting_uniform_circle"},
    {"mpt.collision_free_constraints.vehicle_circles.fitting_uniform_circle.num", 10},
    {"mpt.use_acados", false}, {"mpt.option.optimize_up_to_input_stop", true}, {"replan.max_delta_time_sec", 0.3},
    {"mpt.option.refine_until_footprint_valid", true},
    {"mpt.collision_free_constraints.option.hard_footprint_constraint", true},
    {"option.enable_drivable_area_recovery", false},
    {"option.enable_outside_drivable_area_stop", true},
    {"option.use_footprint_polygon_for_outside_drivable_area_check", true}});
  auto target = std::make_shared<autoware::path_optimizer::PathOptimizer>(options);
  auto io = std::make_shared<rclcpp::Node>("future_blocked_corridor_test");
  auto path_pub = io->create_publisher<autoware_planning_msgs::msg::Path>(
    "/path_optimizer/input/path", 1);
  auto odom_pub = io->create_publisher<nav_msgs::msg::Odometry>(
    "/path_optimizer/input/odometry", 1);
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr output;
  builtin_interfaces::msg::Time expected_stamp;
  auto sub = io->create_subscription<autoware_planning_msgs::msg::Trajectory>(
    "/path_optimizer/output/path", 1, [&](autoware_planning_msgs::msg::Trajectory::ConstSharedPtr message) {
      if (message->header.stamp == expected_stamp) output = message;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(target);
  executor.add_node(io);
  nav_msgs::msg::Odometry odom;
  odom.pose.pose.orientation.w = 1.0;
  autoware_planning_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int x = -40; x <= 140; ++x) {
    autoware_planning_msgs::msg::PathPoint point;
    point.pose.position.x = x;
    point.pose.orientation.w = 1.0;
    point.longitudinal_velocity_mps = 2.0;
    path.points.push_back(point);
    auto bound = point.pose.position;
    bound.y = 10.0;
    path.left_bound.push_back(bound);
    bound.y *= -1.0;
    path.right_bound.push_back(bound);
  }
  const auto publish = [&]() {
    output.reset();
    path.header.stamp = io->now();
    expected_stamp = path.header.stamp;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!output && std::chrono::steady_clock::now() < deadline) {
      odom.header.stamp = io->now();
      odom_pub->publish(odom);
      executor.spin_some();
      path_pub->publish(path);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(output);
  };
  // A newly assigned route has no previous optimized path. It must still
  // solve an approach ending before a distant occupied corridor, while
  // preserving the same full-body constraints and stop margin.
  for (auto & point : path.left_bound) if (point.x >= 30.0) point.y = 0.1;
  for (auto & point : path.right_bound) if (point.x >= 30.0) point.y = -0.1;
  publish();
  ASSERT_TRUE(output);
  bool cold_forward = false;
  bool cold_stop = false;
  for (const auto & point : output->points) {
    if (point.pose.position.x >= 0.0 && point.pose.position.x <= 5.0) {
      EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 2.0);
      cold_forward = true;
    }
    if (point.longitudinal_velocity_mps == 0.0 && point.pose.position.x >= 10.0 &&
        point.pose.position.x < 30.0) cold_stop = true;
  }
  EXPECT_TRUE(cold_forward);
  EXPECT_TRUE(cold_stop);
  for (auto & point : path.left_bound) point.y = 10.0;
  for (auto & point : path.right_bound) point.y = -10.0;
  std::this_thread::sleep_for(std::chrono::milliseconds(350));
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) {
    EXPECT_NEAR(point.pose.position.y, 0.0, 0.01);
    EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 2.0);
  }
  // The present corridor is free, but the future one is physically impassable.
  // Solve a current, full-body-feasible stopping path. A cached failure must
  // not put an immediate stop under a moving bus when its 3 s timer expires.
  for (auto & point : path.left_bound) if (point.x >= 30.0) point.y = 0.1;
  for (auto & point : path.right_bound) if (point.x >= 30.0) point.y = -0.1;
  const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(3500);
  do {
    publish();
    ASSERT_TRUE(output);
    bool forward_motion = false;
    bool safe_stop = false;
    for (const auto & point : output->points) {
      if (point.pose.position.x >= 0.0 && point.pose.position.x <= 5.0) {
        EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 2.0);
        forward_motion = true;
      }
      if (point.longitudinal_velocity_mps == 0.0 && point.pose.position.x >= 10.0 &&
          point.pose.position.x < 30.0) safe_stop = true;
    }
    EXPECT_TRUE(forward_motion);
    EXPECT_TRUE(safe_stop);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  } while (std::chrono::steady_clock::now() < until);
  // A fresh full solve releases the stop once the actual corridor is free.
  for (auto & point : path.left_bound) point.y = 10.0;
  for (auto & point : path.right_bound) point.y = -10.0;
  std::this_thread::sleep_for(std::chrono::milliseconds(350));
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) {
    if (point.pose.position.x >= 0.0 && point.pose.position.x <= 60.0) {
      EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 2.0);
    }
  }
  // An actually impassable current corridor must still stop the vehicle.
  for (auto & point : path.left_bound) point.y = 0.1;
  for (auto & point : path.right_bound) point.y = -0.1;
  publish();
  ASSERT_TRUE(output);
  for (const auto & point : output->points) {
    if (point.pose.position.x >= 0.0) {
      EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 0.0);
    }
  }
  executor.remove_node(target);
  executor.remove_node(io);
  rclcpp::shutdown();
}

TEST(PlanningModuleInterfaceTest, TerminalGoalKeepsRequestedHeadingAcrossRefinements)
{
  rclcpp::init(0, nullptr);
  const auto test_dir = ament_index_cpp::get_package_share_directory("autoware_test_utils");
  const auto package = ament_index_cpp::get_package_share_directory("autoware_path_optimizer");
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", test_dir + "/config/test_vehicle_info.param.yaml",
    "--params-file", test_dir + "/config/test_common.param.yaml", "--params-file",
    test_dir + "/config/test_nearest_search.param.yaml", "--params-file",
    package + "/config/path_optimizer.param.yaml"});
  options.parameter_overrides({{"mpt.use_acados", false},
    {"mpt.option.refinement_iterations", 3},
    {"mpt.option.refine_until_footprint_valid", false},
    {"mpt.weight.goal_lat_error_weight", 10000.0},
    {"mpt.weight.goal_yaw_error_weight", 10000.0},
    {"mpt.collision_free_constraints.option.hard_footprint_constraint", true},
    {"option.enable_outside_drivable_area_stop", true},
    {"option.use_footprint_polygon_for_outside_drivable_area_check", true}});
  auto target = std::make_shared<autoware::path_optimizer::PathOptimizer>(options);
  auto io = std::make_shared<rclcpp::Node>("terminal_goal_reference_test");
  auto path_pub = io->create_publisher<autoware_planning_msgs::msg::Path>(
    "/path_optimizer/input/path", 1);
  auto odom_pub = io->create_publisher<nav_msgs::msg::Odometry>(
    "/path_optimizer/input/odometry", 1);
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr output;
  auto sub = io->create_subscription<autoware_planning_msgs::msg::Trajectory>(
    "/path_optimizer/output/path", 1,
    [&](autoware_planning_msgs::msg::Trajectory::ConstSharedPtr message) { output = message; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(target);
  executor.add_node(io);
  nav_msgs::msg::Odometry odom;
  odom.pose.pose.orientation.w = 1.0;
  autoware_planning_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int x = -20; x <= 30; ++x) {
    autoware_planning_msgs::msg::PathPoint point;
    point.pose.position.x = x;
    point.pose.position.y = x > 20 ? 0.05 * (x - 20) : 0.0;
    // The service pose is horizontal, although the sampled approach has a
    // nonzero terminal tangent. Resampling must not replace that requested yaw.
    point.pose.orientation.w = 1.0;
    point.longitudinal_velocity_mps = x == 30 ? 0.0 : 2.0;
    path.points.push_back(point);
  }
  for (int x = -30; x <= 50; ++x) {
    geometry_msgs::msg::Point bound;
    bound.x = x;
    bound.y = 10.0;
    path.left_bound.push_back(bound);
    bound.y = -10.0;
    path.right_bound.push_back(bound);
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!output && std::chrono::steady_clock::now() < deadline) {
    path.header.stamp = io->now();
    odom.header.stamp = path.header.stamp;
    odom_pub->publish(odom);
    executor.spin_some();
    path_pub->publish(path);
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(output);
  ASSERT_FALSE(output->points.empty());
  const auto & goal = output->points.back();
  EXPECT_NEAR(goal.pose.position.x, 30.0, 0.1);
  EXPECT_NEAR(goal.pose.position.y, 0.5, 0.1);
  EXPECT_NEAR(goal.pose.orientation.z, 0.0, 0.005);
  EXPECT_FLOAT_EQ(goal.longitudinal_velocity_mps, 0.0);
  rclcpp::shutdown();
}
