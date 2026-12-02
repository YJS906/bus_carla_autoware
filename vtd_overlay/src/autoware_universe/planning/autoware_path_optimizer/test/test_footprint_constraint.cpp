// Copyright 2026 selfcar contributors
// SPDX-License-Identifier: Apache-2.0
#include "autoware/path_optimizer/mpt_optimizer.hpp"
#include "autoware/path_optimizer/utils/geometry_utils.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <memory>
#include <vector>

namespace autoware::path_optimizer
{
class FootprintConstraintTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }

  const autoware::vehicle_info_utils::VehicleInfo vehicle =
    autoware::vehicle_info_utils::createVehicleInfo(
      0.63, 0.3, 5.6301014, 2.6166797, 1.6760634, 2.9665202,
      0.7846132, 0.6389555, 4.2528481, 1.0330625);

  PlannerData corridor(double left, double right, double initial_y)
  {
    PlannerData data;
    data.ego_pose.orientation.w = 1.0;
    data.ego_pose.position.y = initial_y;
    data.ego_vel = 2.0;
    for (int x = -40; x <= 140; ++x) {
      TrajectoryPoint point;
      point.pose.position.x = x;
      point.pose.orientation.w = 1.0;
      point.longitudinal_velocity_mps = 2.0;
      data.traj_points.push_back(point);
      auto bound = point.pose.position;
      bound.y = left;
      data.left_bound.push_back(bound);
      bound.y = right;
      data.right_bound.push_back(bound);
    }
    return data;
  }

  PlannerData recordedCorridor(const std::string & filename)
  {
    PlannerData data;
    data.header.frame_id = "map";
    data.ego_vel = 1.5;
    std::ifstream fixture(std::filesystem::path(__FILE__).parent_path() /
      "fixtures" / filename);
    if (!fixture.good()) throw std::runtime_error("Missing recorded corridor fixture");
    std::string line;
    while (std::getline(fixture, line)) {
      if (line.empty() || line.front() == '#') continue;
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream row(line);
      char type;
      double x, y, yaw = 0.0, speed = 0.0;
      row >> type >> x >> y;
      if (type == 'E' || type == 'P') {
        row >> yaw;
        geometry_msgs::msg::Pose pose;
        pose.position.x = x;
        pose.position.y = y;
        pose.orientation.z = std::sin(yaw / 2.0);
        pose.orientation.w = std::cos(yaw / 2.0);
        if (type == 'E') {
          data.ego_pose = pose;
          if (row >> speed) data.ego_vel = speed;
        } else {
          row >> speed;
          TrajectoryPoint point;
          point.pose = pose;
          point.longitudinal_velocity_mps = speed;
          data.traj_points.push_back(point);
        }
      } else {
        geometry_msgs::msg::Point point;
        point.x = x;
        point.y = y;
        (type == 'L' ? data.left_bound : data.right_bound).push_back(point);
      }
    }
    return data;
  }

  void withOptimizer(const std::function<void(MPTOptimizer &)> & run)
  {
    const auto package = ament_index_cpp::get_package_share_directory("autoware_path_optimizer");
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", package + "/config/path_optimizer.param.yaml"});
    options.parameter_overrides({
      {"mpt.use_acados", false},
      {"mpt.solver.max_iterations", 20000},
      {"mpt.solver.adaptive_rho_interval", 50},
      {"mpt.solver.initial_rho", 10.0},
      {"mpt.option.refine_until_footprint_valid", true},
      {"mpt.option.optimize_up_to_input_stop", true},
      {"mpt.option.anticipate_body_clearance", true},
      {"mpt.option.refinement_iterations", 3},
      {"mpt.option.enable_warm_start", true},
      {"mpt.option.fix_ego_kinematic_state", true},
      {"mpt.option.steer_limit_constraint", true},
      {"mpt.avoidance.preserve_input_bounds", true},
      {"mpt.collision_free_constraints.option.hard_footprint_constraint", true},
      {"mpt.collision_free_constraints.vehicle_circles.method", "uniform_circle"},
      {"mpt.collision_free_constraints.vehicle_circles.uniform_circle.num", 10},
      {"mpt.collision_free_constraints.vehicle_circles.uniform_circle.radius_ratio", 1.0},
      {"mpt.weight.soft_collision_free_weight", 100.0},
      {"mpt.weight.straight_reference_weight", 700.0},
      {"mpt.weight.curve_reference_weight", 700.0},
      {"mpt.weight.steer_rate_weight", 70.0},
      {"mpt.clearance.soft_clearance_from_road", 0.63},
      {"mpt.clearance.hard_clearance_from_road", 0.02},
      {"mpt.clearance.straight_soft_clearance_from_road", 0.1}});
    auto node = std::make_shared<rclcpp::Node>("footprint_constraint_test", options);
    EgoNearestParam nearest;
    nearest.dist_threshold = 3.0;
    nearest.yaw_threshold = 1.046;
    TrajectoryParam trajectory;
    trajectory.output_backward_traj_length = 20.0;
    trajectory.output_delta_arc_length = 0.5;
    auto debug = std::make_shared<DebugData>();
    auto keeper = std::make_shared<autoware_utils::TimeKeeper>();
    MPTOptimizer optimizer(node.get(), false, nearest, vehicle, trajectory, debug, keeper);
    run(optimizer);
  }

  std::optional<std::vector<TrajectoryPoint>> optimize(const PlannerData & data)
  {
    std::optional<std::vector<TrajectoryPoint>> result;
    withOptimizer([&](MPTOptimizer & optimizer) { result = optimizer.optimizeTrajectory(data); });
    return result;
  }
};

TEST_F(FootprintConstraintTest, StationaryAnchorChecksEveryPaddedEdge)
{
  auto data = corridor(3.0, -3.0, 0.0);
  auto inside = [&]() {
    return geometry_utils::containsStationaryFootprint(
      data.ego_pose, data.left_bound, data.right_bound, vehicle, 0.12);
  };
  EXPECT_TRUE(inside());
  // An inward notch touches the side between the corners.
  data.left_bound.at(41).y = 2.15;
  EXPECT_FALSE(inside());
  data = corridor(3.0, -3.0, 0.0);
  data.ego_pose.position.x = -37.1;
  EXPECT_FALSE(inside());
  data = corridor(3.0, -3.0, 0.0);
  data.left_bound.at(40).y = -4.0;
  EXPECT_FALSE(inside());
  data.left_bound.clear();
  EXPECT_FALSE(inside());
}

TEST_F(FootprintConstraintTest, ReturnsTowardLaneCentreWithoutCuttingTheBodyAcrossBoundary)
{
  // Reproduce a wide bus displaced into the neighbouring same-direction lane.
  // The centre line is y=0, the painted left edge is y=1.75. A centred full
  // body cannot fit, but the wheel centres fit with about 0.4 m right offset.
  const auto data = corridor(1.75, -5.45, -1.05);
  const auto result = optimize(data);
  ASSERT_TRUE(result);
  size_t settled = 0;
  for (const auto & point : *result) {
    if (point.pose.position.x < 0.0) continue;
    EXPECT_FALSE(geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
      point.pose, data.left_bound, data.right_bound, vehicle, true));
    if (point.pose.position.x >= 20.0 && point.pose.position.x <= 45.0) {
      EXPECT_GT(point.pose.position.y, -0.45);
      EXPECT_LT(point.pose.position.y, -0.34);
      ++settled;
    }
  }
  EXPECT_GT(settled, 10U);
}

TEST_F(FootprintConstraintTest, KeepsCentredReferenceWhenFullBodyFits)
{
  const auto result = optimize(corridor(4.0, -4.0, 0.0));
  ASSERT_TRUE(result);
  for (const auto & point : *result) EXPECT_NEAR(point.pose.position.y, 0.0, 0.01);
}

TEST_F(FootprintConstraintTest, TrackingReserveTightensFutureBodyBounds)
{
  auto data = corridor(1.75, -5.45, -1.05);
  withOptimizer([&](MPTOptimizer & optimizer) {
    optimizer.onParam({
      rclcpp::Parameter("mpt.clearance.hard_clearance_from_road", 0.12),
      rclcpp::Parameter("mpt.clearance.tracking_clearance_from_road", 0.1)});
    const auto result = optimizer.optimizeTrajectory(data);
    ASSERT_TRUE(result);
    size_t checked = 0;
    for (const auto & point : *result) {
      if (point.pose.position.x < 20.0 || point.pose.position.x > 45.0) continue;
      // The 10 cm reserve is in addition to the unchanged 12 cm safety gap.
      EXPECT_LE(point.pose.position.y + vehicle.max_lateral_offset_m, 1.75 - 0.22);
      EXPECT_GT(point.pose.position.y, -0.7);
      ++checked;
    }
    EXPECT_GT(checked, 10U);
    // A current pose violating the original physical margin remains infeasible.
    optimizer.resetPreviousData();
    data.ego_pose.position.y = -0.35;
    EXPECT_FALSE(optimizer.optimizeTrajectory(data));
  });
}

TEST_F(FootprintConstraintTest, ReplanningRetainsTheEstablishedTrackingReserve)
{
  auto data = corridor(1.75, -5.45, -1.05);
  withOptimizer([&](MPTOptimizer & optimizer) {
    optimizer.onParam({
      rclcpp::Parameter("mpt.clearance.hard_clearance_from_road", 0.12),
      rclcpp::Parameter("mpt.clearance.tracking_clearance_from_road", 0.1)});
    for (int step = 0; step < 32; ++step) {
      auto result = optimizer.optimizeTrajectory(data);
      ASSERT_TRUE(result) << "step=" << step;
      if (data.ego_pose.position.x > 15.0) {
        for (const auto & point : *result) {
          if (point.pose.position.x < data.ego_pose.position.x + 1.0 ||
              point.pose.position.x > data.ego_pose.position.x + 5.0) continue;
          // A moving receding horizon must not repeatedly withdraw the extra
          // clearance from the next executable poses as the bus approaches.
          for (const double x : {vehicle.min_longitudinal_offset_m,
                                 vehicle.max_longitudinal_offset_m}) {
            const auto corner = autoware_utils::calc_offset_pose(
              point.pose, x, vehicle.max_lateral_offset_m, 0.0);
            EXPECT_GE(1.75 - corner.position.y, 0.22) << "step=" << step;
          }
        }
      }
      const auto next = std::find_if(result->begin(), result->end(), [&](const auto & point) {
        return point.pose.position.x >= data.ego_pose.position.x + 0.9;
      });
      ASSERT_NE(next, result->end());
      data.ego_pose = next->pose;
    }
  });
}

TEST_F(FootprintConstraintTest, AnticipatesApproachingBoundaryWithoutLosingFeasibility)
{
  // An oncoming vehicle's protected corridor moves toward a 2 m/s bus at
  // 5.4 m/s. A static optimum that offsets only at the current bottleneck
  // reaches the bus before it can follow that offset. Use ideal tracking of
  // the previous solved path, so failures here cannot be blamed on control.
  auto data = corridor(4.0, -4.0, 0.0);
  std::optional<std::vector<TrajectoryPoint>> previous;
  withOptimizer([&](MPTOptimizer & optimizer) {
    optimizer.onParam({rclcpp::Parameter("mpt.clearance.hard_clearance_from_road", 0.12)});
    for (int frame = 0; frame <= 120; ++frame) {
      const double t = frame * 0.1;
      data.ego_pose.position.x = 2.0 * t;
      if (previous) {
        const auto & points = *previous;
        size_t i = 0;
        while (i + 2 < points.size() &&
               points[i + 1].pose.position.x < data.ego_pose.position.x) ++i;
        const double r = std::clamp(
          (data.ego_pose.position.x - points[i].pose.position.x) /
          (points[i + 1].pose.position.x - points[i].pose.position.x), 0.0, 1.0);
        data.ego_pose.position.y = points[i].pose.position.y +
          r * (points[i + 1].pose.position.y - points[i].pose.position.y);
      }
      const double obstacle_start = 60.0 - 5.4 * t;
      for (auto & point : data.left_bound) {
        point.y = point.x >= obstacle_start && point.x <= obstacle_start + 35.0 ? 1.5 : 4.0;
      }
      auto result = optimizer.optimizeTrajectory(data);
      ASSERT_TRUE(result) << "frame=" << frame << " x=" << data.ego_pose.position.x;
      for (const auto & point : *result) {
        if (point.pose.position.x < data.ego_pose.position.x) continue;
        EXPECT_FALSE(geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
          point.pose, data.left_bound, data.right_bound, vehicle, true)) << "frame=" << frame;
      }
      previous = result;
    }
  });
}

TEST_F(FootprintConstraintTest, KeepsBodyEdgesInsideAnInwardBoundaryCorner)
{
  auto data = corridor(1.75, -5.45, -1.05);
  for (auto & bound : data.left_bound) {
    const double distance = std::abs(bound.x - 30.0);
    if (distance < 5.0) bound.y -= 0.2 * (1.0 - distance / 5.0);
  }
  const auto result = optimize(data);
  ASSERT_TRUE(result);
  for (const auto & point : *result) {
    if (point.pose.position.x < 0.0) continue;
    EXPECT_FALSE(geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
      point.pose, data.left_bound, data.right_bound, vehicle, true));
  }
}

TEST_F(FootprintConstraintTest, RejectsCorridorNarrowerThanFullBody)
{
  EXPECT_FALSE(optimize(corridor(1.5, -1.5, 0.0)));
}

TEST_F(FootprintConstraintTest, WarmRefinementsRefreshBoundsAndResetAllStages)
{
  auto data = corridor(1.75, -5.45, -1.05);
  withOptimizer([&](MPTOptimizer & optimizer) {
    for (int frame = 0; frame < 5; ++frame) {
      // Move the rear-axle reference and bring a narrower corner into view.
      data.ego_pose.position.x = frame * 0.2;
      if (frame == 2) {
        for (auto & bound : data.left_bound) {
          const double distance = std::abs(bound.x - 30.0);
          if (distance < 5.0) bound.y -= 0.2 * (1.0 - distance / 5.0);
        }
      }
      const auto result = optimizer.optimizeTrajectory(data);
      ASSERT_TRUE(result);
      for (const auto & point : *result) {
        if (point.pose.position.x < data.ego_pose.position.x) continue;
        EXPECT_FALSE(geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
          point.pose, data.left_bound, data.right_bound, vehicle, true));
      }
    }
    // A cached feasible solution must not survive an infeasible current corridor.
    optimizer.resetPreviousData();
    EXPECT_FALSE(optimizer.optimizeTrajectory(corridor(1.5, -1.5, 0.0)));
    optimizer.resetPreviousData();
    const auto reset = optimizer.optimizeTrajectory(corridor(4.0, -4.0, 0.0));
    ASSERT_TRUE(reset);
    for (const auto & point : *reset) EXPECT_NEAR(point.pose.position.y, 0.0, 0.01);
  });
}
TEST_F(FootprintConstraintTest, WarmStateStillTargetsCurrentLaneCentre)
{
  withOptimizer([&](MPTOptimizer & optimizer) {
    auto data = corridor(4.0, -4.0, 0.0);
    data.header.frame_id = "map";
    ASSERT_TRUE(optimizer.optimizeTrajectory(data));
    for (auto & point : data.traj_points) point.pose.position.y = 0.5;
    const auto shifted = optimizer.optimizeTrajectory(data);
    ASSERT_TRUE(shifted);
    for (const auto & point : *shifted) {
      if (point.pose.position.x >= 30.0 && point.pose.position.x <= 50.0) {
        EXPECT_NEAR(point.pose.position.y, 0.5, 0.05);
      }
    }
    // A new coordinate frame must not inherit the old world-space anchor.
    auto relocated = corridor(4.0, -4.0, -1.0);
    relocated.header.frame_id = "new_map";
    for (auto & point : relocated.traj_points) point.pose.position.y = -1.0;
    const auto reset = optimizer.optimizeTrajectory(relocated);
    ASSERT_TRUE(reset);
    for (const auto & point : *reset) EXPECT_NEAR(point.pose.position.y, -1.0, 0.01);
  });
}
TEST_F(FootprintConstraintTest, FixedYawUsesThePhysicalFrontCornerAtAnInwardBoundary)
{
  const auto data = recordedCorridor("fixed_yaw_corner.csv");
  // The whole recorded fixed body fits. The former zero-yaw linearization
  // declared its front-left constraint infeasible despite 3.6 cm of reserve.
  EXPECT_FALSE(geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
    data.ego_pose, data.left_bound, data.right_bound, vehicle, true));
  const auto result = optimize(data);
  ASSERT_TRUE(result);
}
TEST_F(FootprintConstraintTest, InputStopPrecedesBlockedFutureAndNeedsSolvedRelease)
{
  auto data = corridor(6.0, -6.0, 0.0);
  for (auto & point : data.left_bound) if (point.x >= 45.0) point.y = 0.4;
  for (auto & point : data.right_bound) if (point.x >= 45.0) point.y = -0.4;
  auto stop = data.traj_points.at(70);
  stop.pose.position.x = 30.4;
  stop.longitudinal_velocity_mps = 0.0;
  data.traj_points.insert(data.traj_points.begin() + 71, stop);
  for (auto & point : data.traj_points) {
    if (point.pose.position.x >= 30.4) point.longitudinal_velocity_mps = 0.0;
  }
  withOptimizer([&](MPTOptimizer & optimizer) {
    const auto stopped = optimizer.optimizeTrajectory(data);
    ASSERT_TRUE(stopped);
    ASSERT_TRUE(optimizer.getSolvedInputStopPose());
    EXPECT_NEAR(stopped->back().pose.position.x, 30.4, 0.05);
    EXPECT_NEAR(optimizer.getSolvedInputStopPose()->position.x, 30.4, 0.01);
    for (auto & point : data.traj_points) point.longitudinal_velocity_mps = 2.0;
    EXPECT_FALSE(optimizer.optimizeTrajectory(data));
    ASSERT_TRUE(optimizer.getSolvedInputStopPose());
    EXPECT_NEAR(optimizer.getSolvedInputStopPose()->position.x, 30.4, 0.01);
    for (auto & point : data.left_bound) point.y = 6.0;
    for (auto & point : data.right_bound) point.y = -6.0;
    const auto released = optimizer.optimizeTrajectory(data);
    ASSERT_TRUE(released);
    EXPECT_FALSE(optimizer.getSolvedInputStopPose());
    EXPECT_GT(released->back().pose.position.x, 60.0);
  });
}

TEST_F(FootprintConstraintTest, ImmediateInputStopKeepsForwardGeometryWithZeroVelocity)
{
  auto data = corridor(6.0, -6.0, 0.0);
  for (auto & point : data.traj_points) {
    if (point.pose.position.x >= 0.0) point.longitudinal_velocity_mps = 0.0;
  }
  withOptimizer([&](MPTOptimizer & optimizer) {
    const auto stopped = optimizer.optimizeTrajectory(data);
    ASSERT_TRUE(stopped);
    ASSERT_TRUE(optimizer.getSolvedInputStopPose());
    EXPECT_NEAR(optimizer.getSolvedInputStopPose()->position.x, 0.0, 0.01);
    // An immediate collision stop must keep its zero velocity, while retaining
    // forward states for matching the vehicle after processing/transport delay.
    EXPECT_GE(stopped->back().pose.position.x, 2.0);
    for (const auto & point : *stopped) {
      if (point.pose.position.x >= 0.0) {
        EXPECT_FLOAT_EQ(point.longitudinal_velocity_mps, 0.0);
        EXPECT_FALSE(geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
          point.pose, data.left_bound, data.right_bound, vehicle, true));
      }
    }
  });
}

TEST_F(FootprintConstraintTest, InputStopIncludesBodyBeyondTheRearAxleHorizon)
{
  auto data = corridor(6.0, -6.0, 0.0);
  for (auto & point : data.left_bound) if (point.x >= 34.0) point.y = 1.5;
  for (auto & point : data.traj_points) {
    if (point.pose.position.x >= 30.0) point.longitudinal_velocity_mps = 0.0;
  }
  std::optional<std::vector<TrajectoryPoint>> stopped;
  withOptimizer([&](MPTOptimizer & optimizer) {
    optimizer.onParam({rclcpp::Parameter("mpt.clearance.hard_clearance_from_road", 0.12)});
    stopped = optimizer.optimizeTrajectory(data);
  });
  ASSERT_TRUE(stopped);
  EXPECT_NEAR(stopped->back().pose.position.x, 30.0, 0.1);
  // The rear axle stops before the narrowing, but its front overhang reaches
  // into it. Do not clamp body-bound queries to the last rear-axle sample.
  for (const auto & point : *stopped) {
    if (point.pose.position.x < 0.0) continue;
    SCOPED_TRACE(::testing::Message() << "x=" << point.pose.position.x << " y=" << point.pose.position.y << " yaw=" << tf2::getYaw(point.pose.orientation));
    EXPECT_FALSE(geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
      point.pose, data.left_bound, data.right_bound, vehicle, true));
  }
}

TEST_F(FootprintConstraintTest, TrackingReserveBuildsFromRecordedS01InitialPose)
{
  const auto data = recordedCorridor("s01_tracking_start.csv");
  withOptimizer([&](MPTOptimizer & optimizer) {
    optimizer.onParam({
      rclcpp::Parameter("mpt.weight.curve_reference_weight", 350.0),
      rclcpp::Parameter("mpt.clearance.hard_clearance_from_road", 0.12),
      rclcpp::Parameter("mpt.clearance.tracking_clearance_from_road", 0.1)});
    const auto result = optimizer.optimizeTrajectory(data);
    ASSERT_TRUE(result);
    const auto ego = std::min_element(result->begin(), result->end(), [&](const auto & a, const auto & b) {
      return autoware_utils::calc_distance2d(a.pose, data.ego_pose) <
             autoware_utils::calc_distance2d(b.pose, data.ego_pose);
    });
    // Historical points behind the actual rear axle are not executable poses.
    for (auto it = ego; it != result->end(); ++it) {
      const auto & point = *it;
      EXPECT_FALSE(geometry_utils::isOutsideDrivableAreaFromRectangleFootprint(
        point.pose, data.left_bound, data.right_bound, vehicle, true));
    }
  });
}

}  // namespace autoware::path_optimizer
