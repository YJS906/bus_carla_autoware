// Copyright 2026. Licensed under the Apache License, Version 2.0.
#include "../src/out_of_lane_module.hpp"
#include <rcl/time.h>
#include <gtest/gtest.h>

namespace autoware::motion_velocity_planner
{
struct OutOfLaneModuleTestAccess
{
  static void initialize(OutOfLaneModule & module)
  {
    module.clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    ASSERT_EQ(rcl_enable_ros_time_override(module.clock_->get_clock_handle()), RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(module.clock_->get_clock_handle(), 2000000000LL), RCL_RET_OK);
    module.params_.min_on_duration = 0.3;
    module.params_.min_off_duration = 1.0;
    module.params_.update_distance_th = 10.0;
    module.params_.precision = 0.1;
    module.params_.front_offset = 7.3;
    module.params_.rear_offset = -3.0;
    module.params_.left_offset = 2.1;
    module.params_.right_offset = -1.95;
    geometry_msgs::msg::Pose pose;
    pose.position.x = 3.0;
    pose.orientation.w = 1.0;
    module.slowdown_pose_buffer_.emplace_back(3.0, rclcpp::Time(0, 0, RCL_ROS_TIME), pose, true);
    module.previous_slowdown_pose_ = pose;
  }
  static out_of_lane::EgoData ego()
  {
    out_of_lane::EgoData data;
    data.velocity = 2.7;
    data.min_stop_arc_length = 5.0;
    for (int i = 0; i <= 10; ++i) {
      autoware_planning_msgs::msg::TrajectoryPoint point;
      point.pose.position.x = i;
      point.pose.orientation.w = 1.0;
      data.trajectory_points.push_back(point);
    }
    return data;
  }
  static std::optional<geometry_msgs::msg::Pose> calculate(OutOfLaneModule & m, bool conflict)
  {
    out_of_lane::OutOfLaneData outside;
    if (conflict) {
      out_of_lane::OutOfLanePoint point{};
      point.trajectory_index = 0;
      point.to_avoid = true;
      outside.outside_points.push_back(point);
    }
    return m.calculate_slowdown_pose(ego(), outside);
  }
  static void advance(OutOfLaneModule & m, const int64_t ns)
  {
    ASSERT_EQ(rcl_set_ros_time_override(m.clock_->get_clock_handle(), ns), RCL_RET_OK);
  }
  static bool clear_result(OutOfLaneModule & m)
  {
    VelocityPlanningResult result;
    out_of_lane::OutOfLaneData outside;
    m.update_result(result, std::nullopt, ego(), outside);
    return !m.previous_slowdown_pose_.has_value();
  }
};

TEST(OutOfLaneStopLifecycle, ConfirmedConflictKeepsPreviouslyFeasibleStop)
{
  OutOfLaneModule m;
  OutOfLaneModuleTestAccess::initialize(m);
  auto pose = OutOfLaneModuleTestAccess::calculate(m, true);
  ASSERT_TRUE(pose);
  EXPECT_NEAR(pose->position.x, 3.0, 1e-6);
  OutOfLaneModuleTestAccess::advance(m, 4000000000LL);
  pose = OutOfLaneModuleTestAccess::calculate(m, true);
  ASSERT_TRUE(pose);
  EXPECT_NEAR(pose->position.x, 3.0, 1e-6);
}

TEST(OutOfLaneStopLifecycle, ClearConflictReleasesAfterOriginalOffDuration)
{
  OutOfLaneModule m;
  OutOfLaneModuleTestAccess::initialize(m);
  ASSERT_TRUE(OutOfLaneModuleTestAccess::calculate(m, true));
  OutOfLaneModuleTestAccess::advance(m, 2900000000LL);
  EXPECT_TRUE(OutOfLaneModuleTestAccess::calculate(m, false));
  OutOfLaneModuleTestAccess::advance(m, 3100000000LL);
  EXPECT_FALSE(OutOfLaneModuleTestAccess::calculate(m, false));
}

TEST(OutOfLaneStopLifecycle, ClearedDecisionDoesNotAffectNewStoppingDistance)
{
  OutOfLaneModule m;
  OutOfLaneModuleTestAccess::initialize(m);
  EXPECT_TRUE(OutOfLaneModuleTestAccess::clear_result(m));
}
}  // namespace autoware::motion_velocity_planner
