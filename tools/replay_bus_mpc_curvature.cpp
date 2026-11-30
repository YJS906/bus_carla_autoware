// Offline recorded-path diagnostic: deployed spline resampling and curvature.
// Arrival-order odometry is supplied by the fixture; not closed-loop control.
#include "autoware/mpc_lateral_controller/mpc_utils.hpp"
#include "autoware/motion_utils/trajectory/trajectory.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
namespace mpc = autoware::motion::control::mpc_lateral_controller;
int main(int argc, char ** argv)
{
  if (argc != 2) throw std::runtime_error("Expected fixture CSV");
  std::ifstream input(argv[1]);
  if (!input) throw std::runtime_error("Cannot read fixture");
  mpc::MPCTrajectory raw;
  geometry_msgs::msg::Pose ego;
  double stamp = 0.;
  std::cout << std::setprecision(17) << "time,curvature,nearest_x,nearest_y,points\n";
  const auto flush = [&]() {
    if (raw.empty()) return;
    const auto points = raw.toTrajectoryPoints();
    const auto segment = autoware::motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
      points, ego, 3., 1.046);
    const double offset = autoware::motion_utils::calcLongitudinalOffsetToSegment(
      points, segment, ego.position);
    auto [ok, trajectory] = mpc::MPCUtils::resampleMPCTrajectoryByDistance(raw,.1,segment,offset);
    if (!ok) throw std::runtime_error("Resampling failed");
    const auto nearest = autoware::motion_utils::findFirstNearestIndexWithSoftConstraints(
      trajectory.toTrajectoryPoints(),ego,3.,1.046);
    const auto k = mpc::MPCUtils::calcForwardTrajectoryCurvature(15,trajectory,nearest);
    std::cout << stamp << ',' << k.at(nearest) << ',' << trajectory.x.at(nearest)
              << ',' << trajectory.y.at(nearest) << ',' << trajectory.size() << '\n';
  };
  std::string line;
  while (std::getline(input,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream row(line);
    char kind;
    row >> kind;
    if (kind == 'F') {
      flush(); raw = mpc::MPCTrajectory{};
      double yaw;
      row >> stamp >> ego.position.x >> ego.position.y >> yaw;
      ego.orientation.z = std::sin(yaw/2); ego.orientation.w = std::cos(yaw/2);
    } else if (kind == 'P') {
      double x,y,z,yaw,v;
      row >> x >> y >> z >> yaw >> v;
      raw.push_back(x,y,z,yaw,v,0.,0.,raw.size()*.1);
    } else throw std::runtime_error("Invalid fixture row");
    if (row.fail()) throw std::runtime_error("Incomplete fixture row");
  }
  flush();
}
