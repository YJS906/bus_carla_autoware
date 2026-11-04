#include "test.hpp"
#include "autoware/autonomous_emergency_braking/collision_height.hpp"
#include <limits>

namespace autoware::motion::control::autonomous_emergency_braking::test
{
namespace
{
VehicleInfo bus_info()
{
  VehicleInfo info{};
  info.min_longitudinal_offset_m = -2.9665202;
  info.max_longitudinal_offset_m = 7.3061648;
  info.min_lateral_offset_m = -1.947295;
  info.max_lateral_offset_m = 2.092953;
  info.min_height_offset_m = 0.0;
  info.max_height_offset_m = 4.252848;
  info.vehicle_width_m = 4.040248;
  info.rear_overhang_m = 2.9665202;
  return info;
}
Path straight_path()
{
  Path path;
  for (double x = 0; x <= 13; x += 0.5) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.orientation.w = 1.0;
    path.push_back(pose);
  }
  return path;
}
PredictedObject ground_car()
{
  PredictedObject object;
  object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  object.shape.dimensions.x = 4.7917795;
  object.shape.dimensions.y = 2.16345;
  object.shape.dimensions.z = 1.48766;
  auto & k = object.kinematics;
  k.initial_pose_with_covariance.pose.position.x = 15.1488;
  k.initial_pose_with_covariance.pose.position.y = -1.5944;
  k.initial_pose_with_covariance.pose.position.z = -9.2588;
  k.initial_pose_with_covariance.pose.orientation.w = 1.0;
  for (const auto index : {0, 7, 14, 21, 28, 35}) {
    k.initial_pose_with_covariance.covariance[index] = 0.0001;
  }
  k.initial_twist_with_covariance.twist.linear.x = 5.4278;
  return object;
}
Odometry ego()
{
  Odometry odom;
  odom.pose.pose.orientation.w = 1.0;
  odom.pose.covariance[14] = 0.0001;
  return odom;
}
}  // namespace

TEST(AEBHeight, StackedRoadsAndSameLevel)
{
  auto object = ground_car();
  const auto possible = [&](const auto & value) {
    return height::collision_height_possible(straight_path(), ego(), bus_info(), value, 4.5);
  };
  EXPECT_FALSE(possible(object));
  object.kinematics.initial_pose_with_covariance.pose.position.z = 0.74;
  EXPECT_TRUE(possible(object));
  object.kinematics.initial_pose_with_covariance.pose.position.z = 30.0;
  EXPECT_FALSE(possible(object));
}

TEST(AEBHeight, RampPredictionsAndDescendingEgoKeepCollision)
{
  auto object = ground_car();
  autoware_perception_msgs::msg::PredictedPath prediction;
  prediction.confidence = 0.0;
  auto pose = object.kinematics.initial_pose_with_covariance.pose;
  pose.position.z = 0.74;
  prediction.path.push_back(pose);
  object.kinematics.predicted_paths.push_back(prediction);
  EXPECT_TRUE(height::collision_height_possible(straight_path(), ego(), bus_info(), object, 4.5));
  auto path = straight_path();
  path.back().position.z = -8.0;
  EXPECT_TRUE(height::collision_height_possible(path, ego(), bus_info(), ground_car(), 4.5));
}

TEST(AEBHeight, InvalidOrUncertainDataKeepsCollision)
{
  const auto possible = [&](const auto & value) {
    return height::collision_height_possible(straight_path(), ego(), bus_info(), value, 4.5);
  };
  auto object = ground_car();
  object.shape.dimensions.z = 0.0;
  EXPECT_TRUE(possible(object));
  object = ground_car(); object.shape.type = autoware_perception_msgs::msg::Shape::POLYGON;
  EXPECT_TRUE(possible(object));
  object = ground_car(); object.kinematics.initial_pose_with_covariance.covariance[14] = -1.0;
  EXPECT_TRUE(possible(object));
  object = ground_car(); object.kinematics.initial_pose_with_covariance.covariance[14] = 100.0;
  EXPECT_TRUE(possible(object));
  object = ground_car(); object.kinematics.initial_pose_with_covariance.pose.position.z =
    std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(possible(object));
  auto odom = ego(); odom.pose.covariance[14] = -1.0;
  EXPECT_TRUE(height::collision_height_possible(straight_path(), odom, bus_info(), ground_car(), 4.5));
}

TEST(AEBHeight, TouchingAndVerticalMotionKeepCollision)
{
  EXPECT_TRUE(height::height_ranges_overlap(height::HeightRange{0., 1.}, height::HeightRange{1., 2.}));
  EXPECT_TRUE(height::height_ranges_overlap(std::nullopt, height::HeightRange{1., 2.}));
  auto object = ground_car();
  object.kinematics.initial_twist_with_covariance.twist.linear.z = 3.0;
  EXPECT_TRUE(height::collision_height_possible(straight_path(), ego(), bus_info(), object, 4.5));
}

TEST_F(TestAEB, OptionalHeightInputNeverSuppressesUnknownOrSameLevelObjects)
{
  aeb_node_->vehicle_info_ = bus_info();
  auto velocity = std::make_shared<VelocityReport>(); velocity->longitudinal_velocity = 2.7776;
  aeb_node_->current_velocity_ptr_ = velocity;
  auto objects = std::make_shared<PredictedObjects>();
  objects->header = get_header("base_link", aeb_node_->now());
  objects->objects = {ground_car()}; aeb_node_->predicted_objects_ptr_ = objects;
  auto odom = std::make_shared<Odometry>(ego());
  odom->header = get_header("base_link", aeb_node_->now());
  const auto path = straight_path();
  const auto polygons = aeb_node_->generatePathFootprint(path, 0.0);
  const auto count = [&]() {
    std::vector<ObjectData> result;
    aeb_node_->createObjectDataUsingPredictedObjects(path, polygons, result);
    return result.size();
  };
  EXPECT_GT(count(), 0U);  // Missing covariance input preserves the original result.
  aeb_node_->kinematic_state_ptr_ = odom;
  EXPECT_EQ(count(), 0U);  // Only the provably separated ground vehicle is removed.
  objects->objects[0].kinematics.initial_pose_with_covariance.pose.position.z = 0.74;
  EXPECT_GT(count(), 0U);
  objects->objects[0] = ground_car();
  odom->header.frame_id = "unknown_frame"; EXPECT_GT(count(), 0U);
  odom->header.frame_id = "base_link"; odom->header.stamp = rclcpp::Time(0); EXPECT_GT(count(), 0U);
  odom->header.stamp = aeb_node_->now(); objects->header.stamp = rclcpp::Time(0); EXPECT_GT(count(), 0U);
}
}  // namespace autoware::motion::control::autonomous_emergency_braking::test
