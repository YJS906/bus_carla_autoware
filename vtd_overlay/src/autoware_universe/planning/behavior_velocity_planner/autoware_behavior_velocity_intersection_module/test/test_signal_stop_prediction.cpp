// SPDX-License-Identifier: Apache-2.0
#include "autoware/behavior_velocity_intersection_module/object_manager.hpp"
#include "autoware/behavior_velocity_intersection_module/signal_stop_prediction.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace autoware::behavior_velocity_planner
{
namespace
{
lanelet::LineString3d line(double x1, double y1, double x2, double y2)
{
  static lanelet::Id id = 50000;
  return lanelet::LineString3d(++id,
    {lanelet::Point3d(++id, x1, y1, 0.), lanelet::Point3d(++id, x2, y2, 0.)});
}
lanelet::Lanelet approach()
{
  return lanelet::Lanelet(1000, line(-100., 2., 100., 2.), line(-100., -2., 100., -2.));
}
lanelet::Lanelet crossing()
{
  return lanelet::Lanelet(1001, line(10., -20., 10., 20.), line(14., -20., 14., 20.));
}
autoware_perception_msgs::msg::PredictedObject object(double x, double velocity)
{
  autoware_perception_msgs::msg::PredictedObject obj;
  obj.kinematics.initial_pose_with_covariance.pose.position.x = x;
  obj.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.;
  obj.kinematics.initial_twist_with_covariance.twist.linear.x = velocity;
  obj.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  obj.shape.dimensions.x = 4.; obj.shape.dimensions.y = 2.; obj.shape.dimensions.z = 1.5;
  return obj;
}
bool can_stop(double x, double v, double stop_x = 0.)
{
  ObjectInfo info(unique_identifier_msgs::msg::UUID{});
  info.initialize(object(x,v), approach(), line(stop_x,-2.,stop_x,2.), {123});
  return info.can_stop_at_red_signal(2., 0.5, 0.1, 2., crossing());
}
}  // namespace

TEST(ObjectSignalPrediction, MovingAndWaitingObjectsCanStopBeforeOwnLine)
{
  EXPECT_TRUE(can_stop(-30., 8.));
  EXPECT_TRUE(can_stop(-20., 5.));
  EXPECT_TRUE(can_stop(-4., 0.));
}
TEST(ObjectSignalPrediction, WholeFrontAndBrakingDistanceRemainAuthoritative)
{
  EXPECT_FALSE(can_stop(-1., 0.));  // centre before line, front already over it
  EXPECT_FALSE(can_stop(-5., 5.)); // too close to brake
  EXPECT_FALSE(can_stop(1., 4.));  // already crossed on an earlier phase
  EXPECT_FALSE(can_stop(11., 0.)); // physically occupies ego conflict area
  EXPECT_FALSE(can_stop(-30., 5., 12.)); // stopline beyond entry into conflict
}
TEST(ObjectSignalPrediction, LoopingAttentionLaneUsesTheNextConflict)
{
  auto lane = approach();
  lane.setCenterline(lanelet::LineString3d(60000, {
    lanelet::Point3d(60001, 10., 0., 0.), lanelet::Point3d(60002, 20., 0., 0.),
    lanelet::Point3d(60003, 20., 40., 0.), lanelet::Point3d(60004, -100., 40., 0.),
    lanelet::Point3d(60005, -100., 0., 0.), lanelet::Point3d(60006, 100., 0., 0.)}));
  ObjectInfo info(unique_identifier_msgs::msg::UUID{});
  info.initialize(object(-30., 5.), lane, line(0.,-2.,0.,2.), {123});
  EXPECT_TRUE(info.can_stop_at_red_signal(2.,0.5,0.1,2.,crossing()));
  info.initialize(object(1., 4.), lane, line(0.,-2.,0.,2.), {123});
  EXPECT_FALSE(info.can_stop_at_red_signal(2.,0.5,0.1,2.,crossing()));
  // The front corner at x=10 projects onto the earlier loop segment, but has
  // physically crossed the x=9 stopline. It must not be treated as waiting.
  const lanelet::Lanelet farther_crossing(1002, line(14.,-20.,14.,20.), line(18.,-20.,18.,20.));
  info.initialize(object(8., 0.), lane, line(9.,-2.,9.,2.), {123});
  EXPECT_FALSE(info.can_stop_at_red_signal(2.,0.5,0.1,2.,farther_crossing));
}
TEST(ObjectSignalPrediction, MissingStaleOrMisalignedGeometryCannotRelease)
{
  ObjectInfo info(unique_identifier_msgs::msg::UUID{}); auto obj = object(-20., 0.);
  info.initialize(obj, approach(), line(0.,-2.,0.,2.), {123});
  EXPECT_FALSE(info.can_stop_at_red_signal(2.,0.5,0.51,2.,crossing()));
  EXPECT_FALSE(info.can_stop_at_red_signal(2.,0.5,-0.1,2.,crossing()));
  obj.kinematics.initial_pose_with_covariance.pose.orientation.w = 0.;
  obj.kinematics.initial_pose_with_covariance.pose.orientation.z = 1.;
  info.initialize(obj, approach(), line(0.,-2.,0.,2.), {123});
  EXPECT_FALSE(info.can_stop_at_red_signal(2.,0.5,0.1,2.,crossing()));
  info.initialize(object(-20.,0.), approach(), std::nullopt);
  EXPECT_TRUE(info.signal_ids().empty());
  EXPECT_FALSE(info.can_stop_before_stopline(2.));
  EXPECT_FALSE(info.can_stop_at_red_signal(2.,0.5,0.1,2.,crossing()));
}
TEST(ObjectSignalPrediction, SignalMustBeFreshCertainUnambiguousAndOwnColor)
{
  using Element = autoware_perception_msgs::msg::TrafficLightElement;
  const rclcpp::Time now(10,0,RCL_ROS_TIME);
  TrafficSignalStamped signal; signal.stamp = now;
  Element e; e.color=Element::RED; e.shape=Element::CIRCLE;
  e.status=Element::SOLID_ON; e.confidence=1.; signal.signal.elements={e};
  using signal_stop_prediction::fresh_circle_color;
  EXPECT_TRUE(fresh_circle_color(signal,now,Element::RED));
  EXPECT_FALSE(fresh_circle_color(signal,now,Element::GREEN));
  signal.stamp.sec=9; EXPECT_FALSE(fresh_circle_color(signal,now,Element::RED));
  signal.stamp.sec=11; EXPECT_FALSE(fresh_circle_color(signal,now,Element::RED));
  signal.stamp.sec=10; signal.signal.elements[0].confidence=0.;
  EXPECT_FALSE(fresh_circle_color(signal,now,Element::RED)); // fail-closed bridge RED
  signal.signal.elements[0].confidence=1.; e.color=Element::GREEN;
  signal.signal.elements.push_back(e); EXPECT_FALSE(fresh_circle_color(signal,now,Element::RED));
  signal.signal.elements.clear(); EXPECT_FALSE(fresh_circle_color(signal,now,Element::RED));
}
}  // namespace autoware::behavior_velocity_planner
