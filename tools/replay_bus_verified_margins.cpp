// Offline replay of recorded bounds with real margin annotations and library.
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/map_utils.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
using Json = nlohmann::json;
using namespace autoware::behavior_path_planner::drivable_area_expansion;
int main(int argc, char **argv) {
  if (argc != 3) return 2;
  std::ifstream input(argv[1]);
  if (!input) return 2;
  Json root; input >> root;
  lanelet::LaneletMap map;
  for (const auto & row : root.at("lines")) {
    lanelet::Points3d points;
    for (const auto & p : row.at("points")) {
      lanelet::Point3d point(p.at("id").get<lanelet::Id>(), p.at("xyz")[0],
        p.at("xyz")[1], p.at("xyz")[2]);
      for (const auto & tag : p.at("tags").items()) point.attributes()[tag.key()] = tag.value().get<std::string>();
      points.push_back(point);
    }
    lanelet::LineString3d line(row.at("id").get<lanelet::Id>(), points);
    for (const auto & tag : row.at("tags").items()) line.attributes()[tag.key()] = tag.value().get<std::string>();
    map.add(line);
  }
  std::vector<Point> bound;
  for (const auto & row : root.at("bound")) {
    Point p; p.x=row[0];p.y=row[1];p.z=row[2];bound.push_back(p);
  }
  std::vector<Pose> path;
  for (const auto & row : root.at("path")) {
    Pose p;p.position.x=row[0];p.position.y=row[1];p.position.z=row[2];p.orientation.w=1.0;path.push_back(p);
  }
  std::vector<Polygon2d> objects;
  for (const auto & row : root.at("objects")) {
    Polygon2d polygon;for (const auto & p:row)polygon.outer().emplace_back(p[0],p[1]);objects.push_back(polygon);
  }
  apply_verified_straight_margins(bound,map,objects,path);
  Json output=Json::array();for (const auto & p:bound)output.push_back({p.x,p.y,p.z});
  std::ofstream out(argv[2]);if (!out)return 2;out<<output.dump(2)<<'\n';
  std::cout<<"bound_points="<<bound.size()<<" lines="<<map.lineStringLayer.size()<<'\n';
}
