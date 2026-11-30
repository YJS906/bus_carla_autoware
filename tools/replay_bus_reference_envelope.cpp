// Read-only replay of the exact CSV geometry captured by the boundary planner.
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/reference_envelope.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <map>
#include <chrono>
#include <algorithm>
using namespace autoware::behavior_path_planner::drivable_area_expansion;
int main(int argc, char **argv) {
  if (argc < 3) { std::cerr << "usage: replay INPUT.csv OUTPUT.csv [--last-reference] [--right]\n"; return 2; }
  bool last_reference=false, right=false;
  for (int i=3;i<argc;++i) {
    if (std::string(argv[i])=="--last-reference") last_reference=true;
    else if (std::string(argv[i])=="--right") right=true;
    else return 2;
  }
  std::ifstream input(argv[1]); if (!input) return 2;
  std::map<char,std::vector<Point>> points;
  std::map<char,std::map<size_t,Polygon2d>> polygons;
  std::string line;
  while(std::getline(input,line)) {
    if (line.empty() || line.front()=='#') continue;
    std::replace(line.begin(),line.end(),',',' '); std::istringstream row(line);
    char kind; row>>kind;
    if (kind=='B' || kind=='V') {
      size_t index; double x,y; row>>index>>x>>y;
      if (row.fail()) return 2;
      polygons[kind][index].outer().emplace_back(x,y);
    } else if (kind!='E') {
      Point p; row>>p.x>>p.y>>p.z; if (row.fail()) return 2; points[kind].push_back(p);
    }
  }
  std::vector<Pose> path; for(const auto & p:points['P']) {Pose pose;pose.position=p;path.push_back(pose);}
  MultiPolygon2d objects,references;
  for(const auto & item:polygons['B']) objects.push_back(item.second);
  for(const auto & item:polygons['V']) references.push_back(item.second);
  if (last_reference && !references.empty()) references = {references.back()};
  // Older captures only have the final right bound. Preserve their diagnostic
  // replay and identify it in the output so it cannot be mistaken for an exact input.
  const bool legacy_right = right && !points.count('l');
  const char input_kind = right ? (legacy_right ? 'f' : 'l') : 'L';
  auto bound=points[input_kind];
  const auto started = std::chrono::steady_clock::now();
  const bool success=preserve_free_reference_envelope(bound,points[right ? 'c' : 'C'],path,references,objects);
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - started).count();
  std::ofstream output(argv[2]);if (!output) return 2;output<<std::setprecision(17);
  for(const auto & p:bound) output<<"F,"<<p.x<<','<<p.y<<','<<p.z<<'\n';
  std::cout<<"success="<<success<<" input_stage="<<(legacy_right ? "final" : "before_restoration")<<" function_ms="<<elapsed_ms<<" input_points="<<points[input_kind].size()<<" output_points="<<bound.size()<<'\n';
}
