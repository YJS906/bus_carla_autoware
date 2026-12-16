// Copyright 2023-2024 TIER IV, Inc. All rights reserved.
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

#include "dynamic_obstacle_stop_module.hpp"

#include "collision.hpp"
#include "debug.hpp"
#include "footprint.hpp"
#include "height.hpp"
#include "object_filtering.hpp"
#include "object_stop_decision.hpp"
#include "types.hpp"

#include <autoware/motion_utils/distance/distance.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/parameter.hpp>
#include <autoware_utils/ros/published_time_publisher.hpp>
#include <autoware_utils/ros/update_param.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>
#include <autoware_utils/system/stop_watch.hpp>

#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/primitives/BasicRegulatoryElements.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace autoware::motion_velocity_planner
{

void DynamicObstacleStopModule::init(rclcpp::Node & node, const std::string & module_name)
{
  module_name_ = module_name;
  logger_ = node.get_logger().get_child(ns_);
  clock_ = node.get_clock();

  planning_factor_interface_ =
    std::make_unique<autoware::planning_factor_interface::PlanningFactorInterface>(
      &node, "dynamic_obstacle_stop");

  debug_publisher_ =
    node.create_publisher<visualization_msgs::msg::MarkerArray>("~/" + ns_ + "/debug_markers", 1);
  virtual_wall_publisher_ =
    node.create_publisher<visualization_msgs::msg::MarkerArray>("~/" + ns_ + "/virtual_walls", 1);
  debug_trajectory_publisher_ = node.create_publisher<autoware_planning_msgs::msg::Trajectory>(
    "~/debug/" + ns_ + "/trajectory", 1);
  raw_input_publisher_ = node.create_publisher<autoware_planning_msgs::msg::Trajectory>(
    "~/debug/" + ns_ + "/raw_input", 1);
  smoothed_input_publisher_ = node.create_publisher<autoware_planning_msgs::msg::Trajectory>(
    "~/debug/" + ns_ + "/smoothed_input", 1);
  processing_diag_publisher_ = std::make_shared<autoware_utils::ProcessingTimePublisher>(
    &node, "~/debug/" + ns_ + "/processing_time_ms_diag");

  using autoware_utils::get_or_declare_parameter;
  auto & p = params_;
  const auto key = ns_ + ".carla_turn_followers";
  carla_turn_followers_ = node.has_parameter(key) ? node.get_parameter(key).as_bool()
                                                 : node.declare_parameter<bool>(key, false);
  p.extra_object_width = get_or_declare_parameter<double>(node, ns_ + ".extra_object_width");
  p.minimum_object_velocity =
    get_or_declare_parameter<double>(node, ns_ + ".minimum_object_velocity");
  p.stop_distance_buffer = get_or_declare_parameter<double>(node, ns_ + ".stop_distance_buffer");
  p.time_horizon = get_or_declare_parameter<double>(node, ns_ + ".time_horizon");
  p.hysteresis = get_or_declare_parameter<double>(node, ns_ + ".hysteresis");
  p.add_duration_buffer = get_or_declare_parameter<double>(node, ns_ + ".add_stop_duration_buffer");
  p.remove_duration_buffer =
    get_or_declare_parameter<double>(node, ns_ + ".remove_stop_duration_buffer");
  p.minimum_object_distance_from_ego_trajectory =
    get_or_declare_parameter<double>(node, ns_ + ".minimum_object_distance_from_ego_trajectory");
  p.ignore_unavoidable_collisions =
    get_or_declare_parameter<bool>(node, ns_ + ".ignore_unavoidable_collisions");

  const auto vehicle_info = autoware::vehicle_info_utils::VehicleInfoUtils(node).getVehicleInfo();
  p.ego_lateral_offset =
    std::max(std::abs(vehicle_info.min_lateral_offset_m), vehicle_info.max_lateral_offset_m);
  p.ego_longitudinal_offset = vehicle_info.max_longitudinal_offset_m;
  p.ego_rear_offset = -vehicle_info.min_longitudinal_offset_m;
  p.ego_bounding_center.x =
    (vehicle_info.min_longitudinal_offset_m + vehicle_info.max_longitudinal_offset_m) / 2.0;
  p.ego_bounding_center.y =
    (vehicle_info.min_lateral_offset_m + vehicle_info.max_lateral_offset_m) / 2.0;
  p.ego_bounding_center.z =
    (vehicle_info.min_height_offset_m + vehicle_info.max_height_offset_m) / 2.0;
  // The sphere encloses the entire configured physical body at every attitude.
  p.ego_bounding_radius = 0.5 * std::hypot(
    vehicle_info.max_longitudinal_offset_m - vehicle_info.min_longitudinal_offset_m,
    vehicle_info.max_lateral_offset_m - vehicle_info.min_lateral_offset_m,
    vehicle_info.max_height_offset_m - vehicle_info.min_height_offset_m);
}

void DynamicObstacleStopModule::update_parameters(const std::vector<rclcpp::Parameter> & parameters)
{
  using autoware_utils::update_param;
  auto & p = params_;
  update_param(parameters, ns_ + ".extra_object_width", p.extra_object_width);
  update_param(parameters, ns_ + ".minimum_object_velocity", p.minimum_object_velocity);
  update_param(parameters, ns_ + ".stop_distance_buffer", p.stop_distance_buffer);
  update_param(parameters, ns_ + ".time_horizon", p.time_horizon);
  update_param(parameters, ns_ + ".hysteresis", p.hysteresis);
  update_param(parameters, ns_ + ".add_stop_duration_buffer", p.add_duration_buffer);
  update_param(parameters, ns_ + ".remove_stop_duration_buffer", p.remove_duration_buffer);
  update_param(
    parameters, ns_ + ".minimum_object_distance_from_ego_trajectory",
    p.minimum_object_distance_from_ego_trajectory);
  update_param(parameters, ns_ + ".ignore_unavoidable_collisions", p.ignore_unavoidable_collisions);
}

VelocityPlanningResult DynamicObstacleStopModule::plan(
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & raw_trajectory_points,
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & smoothed_trajectory_points,
  const std::shared_ptr<const PlannerData> planner_data)
{
  VelocityPlanningResult result;
  const auto diagnostic_evidence = [](const std::string & detail) {
    SafetyFactorArray evidence;
    evidence.detail = detail;
    return evidence;
  };
  debug_data_.reset_data();
  // Keep inputs separate from the base class's post-module debug trajectory.
  // Capture even when this module requests no stop: an upstream zero must be
  // distinguishable from a stop inserted here. These have no control subscribers.
  const auto publish_input = [&](const auto & publisher, const auto & points) {
    if (publisher->get_subscription_count() == 0) return;
    autoware_planning_msgs::msg::Trajectory message;
    message.header.frame_id = "map";
    message.header.stamp = clock_->now();
    message.points = points;
    publisher->publish(message);
  };
  publish_input(raw_input_publisher_, raw_trajectory_points);
  publish_input(smoothed_input_publisher_, smoothed_trajectory_points);
  autoware_utils::StopWatch<std::chrono::microseconds> stopwatch;
  if (smoothed_trajectory_points.size() < 2) {
    return result;
  }

  stopwatch.tic();
  stopwatch.tic("preprocessing");
  dynamic_obstacle_stop::EgoData ego_data;
  ego_data.pose = planner_data->current_odometry.pose.pose;
  // Use the supplied body attitude consistently with the XY collision geometry.
  // The enclosing sphere already covers every body point at that attitude;
  // vertical localization variance adds a conservative position margin.
  ego_data.height_padding = dynamic_obstacle_stop::height_uncertainty(
    planner_data->current_odometry.pose.covariance, 0.0)
    .value_or(std::numeric_limits<double>::infinity());
  ego_data.trajectory = smoothed_trajectory_points;
  ego_data.trajectory = autoware::motion_utils::removeOverlapPoints(ego_data.trajectory);
  ego_data.first_trajectory_idx =
    autoware::motion_utils::findNearestSegmentIndex(ego_data.trajectory, ego_data.pose.position);
  ego_data.longitudinal_offset_to_first_trajectory_idx =
    autoware::motion_utils::calcLongitudinalOffsetToSegment(
      ego_data.trajectory, ego_data.first_trajectory_idx, ego_data.pose.position);
  const auto braking_distance = autoware::motion_utils::calcDecelDistWithJerkAndAccConstraints(
                                   planner_data->current_odometry.twist.twist.linear.x, 0.0,
                                   planner_data->current_acceleration.accel.accel.linear.x,
                                   planner_data->velocity_smoother_->getMinDecel(),
                                   planner_data->velocity_smoother_->getMaxJerk(),
                                   planner_data->velocity_smoother_->getMinJerk());
  const auto min_stop_distance = braking_distance.value_or(0.0);
  ego_data.speed = std::abs(planner_data->current_odometry.twist.twist.linear.x);
  ego_data.acceleration_bound = std::max(
    planner_data->velocity_smoother_->getMaxAccel(),
    planner_data->current_acceleration.accel.accel.linear.x);
  if (braking_distance && std::isfinite(*braking_distance)) {
    ego_data.braking_reserve_m = std::max(0.0, *braking_distance) +
      params_.stop_distance_buffer + params_.ego_longitudinal_offset;
  }
  ego_data.earliest_stop_pose = autoware::motion_utils::calcLongitudinalOffsetPose(
    ego_data.trajectory, ego_data.pose.position, min_stop_distance);

  dynamic_obstacle_stop::make_ego_footprint_rtree(ego_data, params_);
  std::unordered_set<std::string> active_objects;
  for (const auto & [id, decision] : object_map_) {
    if (decision.should_be_avoided()) active_objects.insert(id);
  }
  // Keep broad-phase selection conservative; only the confirmed object's
  // narrow-phase envelope receives the extra release margin.
  const double hysteresis = active_objects.empty() ? 0.0 : params_.hysteresis;
  const auto dynamic_obstacles = dynamic_obstacle_stop::filter_predicted_objects(
    planner_data->objects, ego_data, params_, hysteresis);

  const auto preprocessing_duration_us = stopwatch.toc("preprocessing");

  stopwatch.tic("footprints");
  const auto obstacle_forward_footprints =
    dynamic_obstacle_stop::make_forward_footprints(dynamic_obstacles, params_, hysteresis, &active_objects);
  const auto footprints_duration_us = stopwatch.toc("footprints");
  stopwatch.tic("collisions");
  auto collisions = dynamic_obstacle_stop::find_collisions(
    ego_data, dynamic_obstacles, obstacle_forward_footprints, params_);
  // CARLA: distinguish a distant, padding-only warning during a green turn
  // from a collision. Recompute from lane occupancy each cycle, with no
  // retained permission on the outbound lane or after a signal change.
  const auto green_turn = [&]() {
    if (!planner_data->route_handler || params_.ego_longitudinal_offset < 7.0 ||
        params_.ego_lateral_offset < 1.9 || !ego_data.braking_reserve_m) return false;
    const auto map = planner_data->route_handler->getLaneletMapPtr();
    if (!map) return false;
    const auto yaw = tf2::getYaw(ego_data.pose.orientation);
    const auto & p = ego_data.pose.position;
    for (const auto offset : {0.0, params_.ego_longitudinal_offset}) {
      const lanelet::BasicPoint2d xy{p.x + offset * std::cos(yaw), p.y + offset * std::sin(yaw)};
      for (const auto & lane : map->laneletLayer.search(lanelet::BoundingBox2d(xy, xy))) {
        const auto dir = lane.attributeOr("turn_direction", std::string{});
        if ((dir != "left" && dir != "right") || !lane.hasAttribute("source:opendrive:road_id") ||
            !lanelet::geometry::inside(lane, xy)) continue;
        const auto line = lane.centerline();
        double best = 1e9;
        bool aligned = false;
        for (size_t i=1; i<line.size(); ++i) {
          const auto a=line[i-1].basicPoint2d();
          const auto delta=(line[i].basicPoint2d()-a).eval();
          if (delta.squaredNorm()<1e-8) continue;
          const auto u=std::clamp((xy-a).dot(delta)/delta.squaredNorm(),0.,1.);
          const auto distance=(xy-a-u*delta).norm();
          if (distance>=best) continue;
          best=distance;
          aligned=std::abs(p.z-line[i].z())<1.0 &&
            std::cos(yaw-std::atan2(delta.y(),delta.x()))>.87;
        }
        if (!aligned) continue;
        for (const auto & light : lane.regulatoryElementsAs<lanelet::TrafficLight>()) {
          const auto obs=planner_data->get_traffic_signal(light->id(), false);
          if (!obs || obs->signal.elements.size()!=1) continue;
          const double age=(clock_->now()-rclcpp::Time(obs->stamp)).seconds();
          const auto & e=obs->signal.elements.front();
          using Light=autoware_perception_msgs::msg::TrafficLightElement;
          if (age>=0 && age<0.3 && e.color==Light::GREEN && e.status==Light::SOLID_ON &&
              (e.shape==Light::CIRCLE || e.shape==(dir=="left"?Light::LEFT_ARROW:Light::RIGHT_ARROW)))
            return true;
        }
      }
    }
    return false;
  };
  if (!collisions.empty() && green_turn()) {
    auto check=params_;
    // Retain 40cm per side, every branch, all braking reserves, prior
    // active stops and the independent rear, crossing and AEB checks.
    check.extra_object_width=std::min(check.extra_object_width,0.8);
    const auto narrow=dynamic_obstacle_stop::make_forward_footprints(
      dynamic_obstacles,check,hysteresis,&active_objects);
    const auto direct=dynamic_obstacle_stop::find_collisions(ego_data,dynamic_obstacles,narrow,check);
    collisions.erase(std::remove_if(collisions.begin(),collisions.end(),[&](const auto & c) {
      const double ahead=autoware::motion_utils::calcSignedArcLength(
        ego_data.trajectory,ego_data.pose.position,c.point);
      const auto obj=std::find_if(dynamic_obstacles.begin(),dynamic_obstacles.end(),[&](const auto & o){
        return autoware_utils::to_hex_string(o.object_id)==c.object_uuid;});
      using Class=autoware_perception_msgs::msg::ObjectClassification;
      if (obj==dynamic_obstacles.end() || obj->classification.size()!=1 ||
          obj->classification.front().label!=Class::CAR || active_objects.count(c.object_uuid) ||
          !(ahead>*ego_data.braking_reserve_m+ego_data.speed+0.5*ego_data.acceleration_bound) ||
          std::any_of(direct.begin(),direct.end(),[&](const auto & hit){
            return hit.object_uuid==c.object_uuid;})) return false;
      RCLCPP_INFO(logger_,"Green turn: deferred padding-only warning %s at %.2fm",
        c.object_uuid.c_str(),ahead);
      return true;
    }),collisions.end());
  }
  // Confirmation delay must not consume the remaining braking distance for
  // a laterally separated crossing vehicle. Keep the normal confirmation and
  // release timers for every other object, and retain every collision check.
  std::unordered_set<std::string> crossing_objects;
  for (const auto & object : dynamic_obstacles) {
    if (dynamic_obstacle_stop::is_laterally_separated_crossing(object, ego_data, params_)) {
      crossing_objects.insert(autoware_utils::to_hex_string(object.object_id));
    }
  }
  std::unordered_set<std::string> immediate_objects;
  const auto confirmation_travel =
    std::max(0.0, planner_data->current_odometry.twist.twist.linear.x) * params_.add_duration_buffer;
  for (const auto & collision : collisions) {
    const auto distance = autoware::motion_utils::calcSignedArcLength(
      ego_data.trajectory, ego_data.pose.position, collision.point);
    if (crossing_objects.count(collision.object_uuid) &&
        distance <= min_stop_distance + params_.ego_longitudinal_offset +
          params_.stop_distance_buffer + confirmation_travel) {
      immediate_objects.insert(collision.object_uuid);
    }
  }
  update_object_map(
    object_map_, collisions, clock_->now(), ego_data.trajectory, params_, immediate_objects);
  // Missing detections keep the normal release timer. A fresh, stationary
  // track can positively establish clearance for the entire swept bus body.
  const auto release_observed = [&](auto & decisions) {
    const auto stamp = rclcpp::Time(planner_data->predicted_objects_header.stamp, clock_->get_clock_type());
    const double age = (clock_->now() - stamp).seconds();
    for (auto it = decisions.begin(); it != decisions.end();) {
      auto & decision = it->second;
      bool clear = false;
      if (!decision.collision_detected && decision.should_be_avoided() && age >= 0.0 && age <= 0.2) {
        for (const auto & tracked : planner_data->objects) {
          const auto & object = tracked->predicted_object;
          if (autoware_utils::to_hex_string(object.object_id) == it->first) {
            clear = dynamic_obstacle_stop::stopped_vehicle_clear_of_corridor(ego_data, object, params_);
            break;
          }
        }
      }
      if (decision.confirmed_stationary_clearance(stamp, clear, params_.add_duration_buffer)) {
        RCLCPP_INFO(logger_, "Released stationary crossing track %s after %.2f s of verified body clearance",
          it->first.c_str(), (stamp - *decision.first_clear_stamp).seconds());
        it = decisions.erase(it);
      } else {
        ++it;
      }
    }
  };
  release_observed(object_map_);
  // Retain the largest approach reserve until this object's collision decision
  // expires. Otherwise slowing down would move the stop forward again.
  for (const auto & object : planner_data->objects) {
    const auto & predicted = object->predicted_object;
    const auto id = autoware_utils::to_hex_string(predicted.object_id);
    const auto it = object_map_.find(id);
    if (it == object_map_.end() || !it->second.should_be_avoided()) continue;
    const auto index = autoware::motion_utils::findNearestIndex(
      ego_data.trajectory, it->second.collision_point);
    const auto angle = tf2::getYaw(predicted.kinematics.initial_pose_with_covariance.pose.orientation) -
      tf2::getYaw(ego_data.trajectory[index].pose.orientation);
    const auto along_velocity =
      predicted.kinematics.initial_twist_with_covariance.twist.linear.x * std::cos(angle);
    const auto margin = dynamic_obstacle_stop::approaching_stop_margin(
      planner_data->current_odometry.twist.twist.linear.x,
      planner_data->current_acceleration.accel.accel.linear.x,
      planner_data->velocity_smoother_->getMinDecel(),
      planner_data->velocity_smoother_->getMinJerk(),
      planner_data->velocity_smoother_->getMaxJerk(),
      -std::max(-along_velocity, it->second.collision_approach_speed), params_.add_duration_buffer);
    it->second.approach_stop_margin = std::max(it->second.approach_stop_margin, margin);
    const auto stop_distance = autoware::motion_utils::calcSignedArcLength(
      ego_data.trajectory, ego_data.pose.position, it->second.collision_point) -
      params_.ego_longitudinal_offset - params_.stop_distance_buffer;
    const auto ego_confirmation_travel =
      std::max(0.0, planner_data->current_odometry.twist.twist.linear.x) * params_.add_duration_buffer;
    if (!it->second.anticipatory_stop_pose && margin > 0.0 &&
        dynamic_obstacle_stop::is_directly_approaching(predicted, ego_data, params_) &&
        stop_distance <= min_stop_distance + it->second.approach_stop_margin + ego_confirmation_travel) {
      // Latch a physically feasible braking target before the moving collision
      // target consumes the braking reserve. The original collision stop below
      // remains authoritative if it is earlier than this anticipatory target.
      // Reserve the existing confirmation interval for command propagation;
      // the downstream controller cannot start braking at this exact instant.
      const auto feasible_stop = autoware::motion_utils::calcLongitudinalOffsetPose(
        ego_data.trajectory, ego_data.pose.position, min_stop_distance + ego_confirmation_travel);
      it->second.anticipatory_stop_pose = feasible_stop.value_or(ego_data.trajectory.back().pose);
    }
  }
  std::optional<geometry_msgs::msg::Point> earliest_collision =
    dynamic_obstacle_stop::find_earliest_collision(object_map_, ego_data);
  const auto collisions_duration_us = stopwatch.toc("collisions");
  if (earliest_collision) {
    const auto arc_length_diff = autoware::motion_utils::calcSignedArcLength(
      ego_data.trajectory, *earliest_collision, ego_data.pose.position);
    const auto can_stop_before_limit = arc_length_diff < min_stop_distance -
                                                           params_.ego_longitudinal_offset -
                                                           params_.stop_distance_buffer;
    const auto stop_pose = can_stop_before_limit
                             ? autoware::motion_utils::calcLongitudinalOffsetPose(
                                 ego_data.trajectory, *earliest_collision,
                                 -params_.stop_distance_buffer - params_.ego_longitudinal_offset)
                             : ego_data.earliest_stop_pose;
    // A detected collision must keep a stop request even when its buffered
    // target falls behind the cropped input trajectory. Returning no stop
    // here releases the vehicle while the avoidance decision is still active.
    // Hold the current pose; never move the target forward past a collision.
    const auto retained_stop_pose = [&]() {
      // The internally smoothed trajectory and measured pose can both be off
      // the raw path. Keep the selected longitudinal stop on that existing
      // path, including a valid earliest-braking target, without a steering kink.
      // A route handoff can shorten the input before a retained collision.
      // If its buffered target is beyond the cropped path, preserve a stop
      // at that earlier endpoint. An empty target behind the input still
      // holds current progress, rather than releasing the active stop.
      const bool buffered_target_beyond_end = !stop_pose && can_stop_before_limit &&
        autoware::motion_utils::calcSignedArcLength(
          ego_data.trajectory, ego_data.trajectory.back().pose.position, *earliest_collision) >
        params_.ego_longitudinal_offset + params_.stop_distance_buffer;
      const auto & target_pose = stop_pose ? *stop_pose :
        (buffered_target_beyond_end ? ego_data.trajectory.back().pose : ego_data.pose);
      const auto & output_trajectory =
        raw_trajectory_points.empty() ? ego_data.trajectory : raw_trajectory_points;
      const auto path_pose = autoware::motion_utils::calcLongitudinalOffsetPose(
        output_trajectory, target_pose.position, 0.0);
      if (path_pose) return *path_pose;
      const auto nearest = autoware::motion_utils::findNearestIndex(
        output_trajectory, target_pose.position);
      return output_trajectory.at(nearest).pose;
    }();
    debug_data_.stop_pose = retained_stop_pose;
    result.stop_points.push_back(retained_stop_pose.position);
    std::string decision_detail = "forward min_stop_distance=" + std::to_string(min_stop_distance) +
      " collision_to_ego=" + std::to_string(arc_length_diff) +
      " can_stop_before_limit=" + std::to_string(can_stop_before_limit) +
      " collision_xy=" + std::to_string(earliest_collision->x) + "," +
      std::to_string(earliest_collision->y) +
      " selected_stop_xy=" + (stop_pose ? std::to_string(stop_pose->position.x) + "," +
        std::to_string(stop_pose->position.y) : "none");
    for (const auto & [id, decision] : object_map_) {
      if (decision.should_be_avoided() && decision.collision_point.x == earliest_collision->x &&
          decision.collision_point.y == earliest_collision->y) {
        decision_detail += " uuid=" + id + " collision_detected=" +
          std::to_string(decision.collision_detected) + " last_detection_age=" +
          std::to_string((clock_->now() - *decision.last_stop_decision_time).seconds());
      }
    }
    planning_factor_interface_->add(
      smoothed_trajectory_points, ego_data.pose, retained_stop_pose, PlanningFactor::STOP,
      diagnostic_evidence(decision_detail), true, 0.0, 0.0, "forward");
    create_virtual_walls();
  }

  // Add an earlier reserve stop; keep the original collision stop unchanged.
  // This guarantees that anticipation cannot move an existing stop forward.
  for (const auto & entry : object_map_) {
    const auto & decision = entry.second;
    if (!decision.should_be_avoided() || !decision.anticipatory_stop_pose) continue;
    const auto & selected = *decision.anticipatory_stop_pose;
    const auto & output = raw_trajectory_points.empty() ? ego_data.trajectory : raw_trajectory_points;
    const auto projected = autoware::motion_utils::calcLongitudinalOffsetPose(
      output, selected.position, 0.0);
    const auto pose = projected ? *projected :
      output.at(autoware::motion_utils::findNearestIndex(output, selected.position)).pose;
    result.stop_points.push_back(pose.position);
    planning_factor_interface_->add(
      smoothed_trajectory_points, ego_data.pose, pose, PlanningFactor::STOP,
      diagnostic_evidence("uuid=" + entry.first + " min_stop_distance=" +
        std::to_string(min_stop_distance)), true, 0.0, 0.0, "anticipatory");
  }

  // The forward planner footprint starts at base_link. Keep that pipeline
  // unchanged and add protection for vehicles starting across the actual rear.
  // Proximity/unavoidable filters intended for front oncoming traffic must not
  // hide a side crossing of this currently occupied part of the body.
  std::vector<autoware_perception_msgs::msg::PredictedObject> rear_objects;
  for (const auto & [id, decision] : rear_object_map_) {
    if (decision.should_be_avoided()) active_objects.insert(id);
  }
  const auto stamp = rclcpp::Time(planner_data->predicted_objects_header.stamp, clock_->get_clock_type());
  const double age = (clock_->now() - stamp).seconds();
  if (carla_turn_followers_) {
    const auto & p = ego_data.pose.position;
    const auto gap = trail_.empty() ? 0.0 :
      std::hypot(p.x-trail_.back().position.x, p.y-trail_.back().position.y);
    if (gap > 2.0 || planner_data->current_odometry.twist.twist.linear.x < -0.05) trail_.clear();
    if (trail_.empty() || gap >= 0.4) trail_.push_back(ego_data.pose);
    if (trail_.size() > 100) trail_.erase(trail_.begin());
  }
  const double rear_hysteresis = active_objects.empty() ? 0.0 : params_.hysteresis;
  for (const auto & entry : planner_data->objects) {
    const auto & object = entry->predicted_object;
    // CARLA TM controls followers. Only omit the auxiliary frozen-rear test.
    // Forward swept collisions, cut-ins, crossing traffic and AEB remain live.
    if (carla_turn_followers_ && age >= 0.0 && age <= 0.2 &&
        dynamic_obstacle_stop::follows_traversed_lane(ego_data, object, params_, trail_)) {
      const auto id = autoware_utils::to_hex_string(object.object_id);
      rear_object_map_.erase(id);
      RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000, "CARLA rear-only follower %s", id.c_str());
      continue;
    }
    if (dynamic_obstacle_stop::is_vehicle(object) &&
        object.kinematics.initial_twist_with_covariance.twist.linear.x >= params_.minimum_object_velocity &&
        dynamic_obstacle_stop::is_in_range(object, ego_data.trajectory, params_, rear_hysteresis)) {
      rear_objects.push_back(object);
    }
  }
  const auto rear_predictions = dynamic_obstacle_stop::make_forward_footprints(
    rear_objects, params_, rear_hysteresis, &active_objects);
  const auto rear_collisions = dynamic_obstacle_stop::find_rear_collisions(
    ego_data, rear_objects, rear_predictions, params_);
  std::unordered_set<std::string> immediate_rear;
  for (const auto & collision : rear_collisions) immediate_rear.insert(collision.object_uuid);
  // End a rear-only hold once the observed vehicle is outside the reserve
  // and the current predictions no longer indicate a rear collision.
  for (const auto & entry : planner_data->objects) {
    const auto & object = entry->predicted_object;
    const auto id = autoware_utils::to_hex_string(object.object_id);
    if (rear_object_map_.count(id) && !immediate_rear.count(id) &&
        dynamic_obstacle_stop::rear_body_gap(ego_data, object, params_) >
          dynamic_obstacle_stop::rear_reserve_range_m) {
      rear_object_map_.erase(id);
    }
  }
  // A prediction reaching the presently occupied rear has no forward reserve
  // in which to spend confirmation delay. Retain the existing release buffer.
  update_object_map(rear_object_map_, rear_collisions, clock_->now(), ego_data.trajectory,
    params_, immediate_rear);
  release_observed(rear_object_map_);
  for (auto & entry : rear_object_map_) {
    auto & decision = entry.second;
    if (!decision.should_be_avoided()) continue;
    if (!decision.anticipatory_stop_pose) {
      const double propagation_travel = std::max(0.0,
        planner_data->current_odometry.twist.twist.linear.x) * params_.add_duration_buffer;
      decision.anticipatory_stop_pose = autoware::motion_utils::calcLongitudinalOffsetPose(
        ego_data.trajectory, ego_data.pose.position, min_stop_distance + propagation_travel)
        .value_or(ego_data.trajectory.back().pose);
    }
    const auto & output = raw_trajectory_points.empty() ? ego_data.trajectory : raw_trajectory_points;
    const auto & selected = *decision.anticipatory_stop_pose;
    const auto projected = autoware::motion_utils::calcLongitudinalOffsetPose(
      output, selected.position, 0.0);
    const auto pose = projected ? *projected :
      output.at(autoware::motion_utils::findNearestIndex(output, selected.position)).pose;
    result.stop_points.push_back(pose.position);
    planning_factor_interface_->add(
      smoothed_trajectory_points, ego_data.pose, pose, PlanningFactor::STOP,
      diagnostic_evidence("uuid=" + entry.first + " min_stop_distance=" +
        std::to_string(min_stop_distance)), true, 0.0, 0.0, "rear");
  }

  debug_publisher_->publish(create_debug_marker_array());
  virtual_wall_publisher_->publish(virtual_wall_marker_creator.create_markers());

  const auto total_time_us = stopwatch.toc();
  RCLCPP_DEBUG(
    logger_,
    "Total time = %2.2fus\n\tpreprocessing = %2.2fus\n\tfootprints = "
    "%2.2fus\n\tcollisions = %2.2fus\n",
    total_time_us, preprocessing_duration_us, footprints_duration_us, collisions_duration_us);
  debug_data_.ego_footprints = ego_data.trajectory_footprints;
  debug_data_.obstacle_footprints.clear();
  for (const auto & object_sweeps : obstacle_forward_footprints) {
    for (const auto & sweep : object_sweeps) debug_data_.obstacle_footprints.push_back(sweep.polygon);
  }
  debug_data_.z = ego_data.pose.position.z;
  std::map<std::string, double> processing_times;
  processing_times["preprocessing"] = preprocessing_duration_us / 1000;
  processing_times["footprints"] = footprints_duration_us / 1000;
  processing_times["collisions"] = collisions_duration_us / 1000;
  processing_times["Total"] = total_time_us / 1000;
  processing_diag_publisher_->publish(processing_times);
  return result;
}

visualization_msgs::msg::MarkerArray DynamicObstacleStopModule::create_debug_marker_array()
{
  const auto z = debug_data_.z;
  visualization_msgs::msg::MarkerArray array;
  std::string ns = "collisions";
  const auto collision_markers =
    dynamic_obstacle_stop::debug::make_collision_markers(object_map_, ns, z, clock_->now());
  dynamic_obstacle_stop::debug::add_markers(
    array, debug_data_.prev_collisions_nb, collision_markers, ns);
  ns = "rear_collisions";
  const auto rear_markers = dynamic_obstacle_stop::debug::make_collision_markers(
    rear_object_map_, ns, z, clock_->now());
  dynamic_obstacle_stop::debug::add_markers(
    array, debug_data_.prev_rear_collisions_nb, rear_markers, ns);
  ns = "dynamic_obstacles_footprints";
  const auto obstacle_footprint_markers =
    dynamic_obstacle_stop::debug::make_polygon_markers(debug_data_.obstacle_footprints, ns, z);
  dynamic_obstacle_stop::debug::add_markers(
    array, debug_data_.prev_dynamic_obstacles_nb, obstacle_footprint_markers, ns);
  ns = "ego_footprints";
  const auto ego_footprint_markers =
    dynamic_obstacle_stop::debug::make_polygon_markers(debug_data_.ego_footprints, ns, z);
  dynamic_obstacle_stop::debug::add_markers(
    array, debug_data_.prev_ego_footprints_nb, ego_footprint_markers, ns);
  return array;
}

void DynamicObstacleStopModule::create_virtual_walls()
{
  if (debug_data_.stop_pose) {
    autoware::motion_utils::VirtualWall virtual_wall;
    virtual_wall.text = "dynamic_obstacle_stop";
    virtual_wall.longitudinal_offset = params_.ego_longitudinal_offset;
    virtual_wall.style = autoware::motion_utils::VirtualWallType::stop;
    virtual_wall.pose = *debug_data_.stop_pose;
    virtual_wall_marker_creator.add_virtual_wall(virtual_wall);
  }
}

}  // namespace autoware::motion_velocity_planner

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::motion_velocity_planner::DynamicObstacleStopModule,
  autoware::motion_velocity_planner::PluginModuleInterface)
