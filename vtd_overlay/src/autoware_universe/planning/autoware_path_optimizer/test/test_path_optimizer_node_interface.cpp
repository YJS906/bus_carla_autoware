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

#include <memory>
#include <string>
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
