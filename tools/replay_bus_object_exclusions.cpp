// Read-only object-exclusion replay; no ROS publishers or CARLA connection.
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/footprints.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
using Json = nlohmann::json;
using namespace autoware::behavior_path_planner::drivable_area_expansion;
geometry_msgs::msg::Pose pose(const Json & j) {
  geometry_msgs::msg::Pose p;
  p.position.x=j["position"]["x"];p.position.y=j["position"]["y"];p.position.z=j["position"]["z"];
  p.orientation.x=j["orientation"]["x"];p.orientation.y=j["orientation"]["y"];
  p.orientation.z=j["orientation"]["z"];p.orientation.w=j["orientation"]["w"];return p;
}
int main(int argc,char **argv) {
  if(argc!=3)return 2;
  std::ifstream input(argv[1]);Json root;input>>root;
  const auto & v=root.at("vehicle");DrivableAreaExpansionParameters params;
  params.vehicle_info=autoware::vehicle_info_utils::createVehicleInfo(
    v["wheel_radius"],v["wheel_width"],v["wheel_base"],v["wheel_tread"],
    v["front_overhang"],v["rear_overhang"],v["left_overhang"],v["right_overhang"],
    v["vehicle_height"],v["max_steer_angle"]);
  params.object_exclusion.exclude_dynamic=true;params.object_exclusion.exclude_static=true;
  const auto & margins=root.at("margins");
  params.object_exclusion.front_offset=margins["front"];params.object_exclusion.rear_offset=margins["rear"];
  params.object_exclusion.left_offset=margins["left"];params.object_exclusion.right_offset=margins["right"];
  const auto & m=root.at("messages");const auto & odom=m.at("/localization/kinematic_state");
  const auto ego=pose(odom["pose"]["pose"]);
  const auto covariance=odom["pose"]["covariance"].get<std::array<double,36>>();
  std::vector<geometry_msgs::msg::Pose> path;
  for(const auto & p:m.at("/planning/scenario_planning/lane_driving/motion_planning/path_smoother/path")["points"])path.push_back(pose(p["pose"]));
  Json output=Json::array();
  for(const auto & j:m.at("/perception/object_recognition/objects")["objects"]) {
    autoware_perception_msgs::msg::PredictedObjects objects;objects.objects.resize(1);auto & o=objects.objects.front();
    for(const auto & c:j["classification"]) {autoware_perception_msgs::msg::ObjectClassification q;q.label=c["label"];q.probability=c["probability"];o.classification.push_back(q);}
    o.shape.dimensions.x=j["shape"]["dimensions"]["x"];o.shape.dimensions.y=j["shape"]["dimensions"]["y"];o.shape.dimensions.z=j["shape"]["dimensions"]["z"];
    const auto & k=j["kinematics"];o.kinematics.initial_pose_with_covariance.pose=pose(k["initial_pose_with_covariance"]["pose"]);
    o.kinematics.initial_pose_with_covariance.covariance=k["initial_pose_with_covariance"]["covariance"].get<std::array<double,36>>();
    o.kinematics.initial_twist_with_covariance.covariance=k["initial_twist_with_covariance"]["covariance"].get<std::array<double,36>>();
    auto & velocity=o.kinematics.initial_twist_with_covariance.twist.linear;
    velocity.x=k["initial_twist_with_covariance"]["twist"]["linear"]["x"];velocity.y=k["initial_twist_with_covariance"]["twist"]["linear"]["y"];velocity.z=k["initial_twist_with_covariance"]["twist"]["linear"]["z"];
    for(const auto & branch:k["predicted_paths"]) {
      autoware_perception_msgs::msg::PredictedPath b;b.confidence=branch["confidence"];
      b.time_step.sec=branch["time_step"]["sec"];b.time_step.nanosec=branch["time_step"]["nanosec"];
      for(const auto & p:branch["path"])b.path.push_back(pose(p));o.kinematics.predicted_paths.push_back(b);
    }
    const auto old=create_object_footprints(objects,params,ego,path);
    const auto filtered=create_object_footprints(objects,params,ego,path,covariance);
    const auto serialize = [](const auto & footprints) {
      Json polygons=Json::array();
      for(const auto & poly:footprints) {
        Json points=Json::array();
        for(const auto & p:poly.outer())points.push_back({p.x(),p.y()});
        polygons.push_back(points);
      }
      return polygons;
    };
    output.push_back({{"uuid",j["object_id"]["uuid"]},{"legacy_count",old.size()},
      {"height_count",filtered.size()},{"legacy_polygons",serialize(old)},
      {"polygons",serialize(filtered)}});
  }
  std::ofstream out(argv[2]);out<<output.dump(2)<<'\n';
  std::cout<<"objects="<<output.size()<<'\n';
}
