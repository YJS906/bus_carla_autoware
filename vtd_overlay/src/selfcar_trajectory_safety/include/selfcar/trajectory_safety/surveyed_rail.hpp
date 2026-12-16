// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "rosa_contour.hpp"
#include <fstream>

namespace autoware::path_optimizer::rosa
{
// Simulation-only survey, ROS map frame. Missing or sparse data keeps the full profile.
struct Rail {
  double x,y,z,yaw,depth,width,neighbour;
  double along(double a,double b) const {return (a-x)*std::cos(yaw)+(b-y)*std::sin(yaw);}
  double across(double a,double b) const {return (b-y)*std::cos(yaw)-(a-x)*std::sin(yaw);}
};
inline const std::vector<Rail> & survey()
{
  static const auto data=[]{
    std::ifstream file("/opt/carla_overlay/share/rosa_low_rail.tsv");
    std::vector<Rail> samples;
    Rail r;
    while(file>>r.x>>r.y>>r.z>>r.yaw>>r.depth>>r.width>>r.neighbour)
      if(r.depth>0 && r.depth<0.65 && r.width>r.neighbour && r.neighbour>0.0) samples.push_back(r);
    return samples;
  }();
  return data;
}
inline const Rail * section(double x,double y,double z,double lo,double hi)
{
  const auto & rows=survey();
  for(size_t i=2;i+2<rows.size();++i) {
    const auto & r=rows[i];
    if(std::abs(r.x-x)>r.width+3 || std::abs(r.y-y)>r.width+3 || std::abs(z-r.z)>.35 ||
       std::abs(r.along(x,y))>.056) continue;
    const double side=r.across(x,y);
    if(side<lo || side>hi) continue;
    if(std::hypot(rows[i-2].x-rows[i+2].x,rows[i-2].y-rows[i+2].y)<.42) return &r;
  }
  return nullptr;
}
// Cap additions at the outermost contiguous same-direction lane.
// Only pull an expanded edge inward. Never widen a narrower input.
template<class Points> void capOuterRoad(Points & right)
{
  for(auto & p:right) {
    const auto * r=section(p.x,p.y,p.z,-15.,-5.);
    // A gap in the left barrier survey need not break the opposite
    // road edge. Only cap between matching straight cross sections.
    // Never interpolate barrier height, pavement or mirror clearance.
    if (!r) {
      const auto & rows=survey();
      for (size_t i=1; i<rows.size(); ++i) {
        const auto & a=rows[i-1];
        const auto & b=rows[i];
        if (std::abs(a.z-p.z)>.35 || std::abs(b.z-p.z)>.35 ||
            std::abs(a.width-b.width)>.01 || std::cos(a.yaw-b.yaw)<.99999 ||
            std::abs(a.across(b.x,b.y))>.01 || a.along(b.x,b.y)>1.5 ||
            a.along(p.x,p.y)<0 || b.along(p.x,p.y)>0) continue;
        if (std::abs(a.across(p.x,p.y)+a.width)<2.) { r=&a; break; }
      }
    }
    if(!r) continue;
    const double excess=-r->across(p.x,p.y)-r->width;
    if(excess<=0 || excess>2.) continue;
    p.x-=excess*std::sin(r->yaw);
    p.y+=excess*std::cos(r->yaw);
  }
}
template<class Points> void applySurvey(Points & left)
{
  for(auto & p:left) {
    const auto * r=section(p.x,p.y,p.z,-.006,.63);
    if(!r) continue;
    // Keep the measured edge and allow a gradual transition onto a
    // narrower barrier. A measured point never permits widening a bound
    // inside the lane or a discontinuity across a survey gap.
    double usable=r->depth;
    for (const auto & next : survey()) {
      const auto ds=std::hypot(next.x-r->x,next.y-r->y);
      if(ds<5.) usable=std::min(usable,next.depth+.14*ds);
    }
    const double shift=usable-.015-r->across(p.x,p.y);
    if(shift<=0) continue;
    p.x-=shift*std::sin(r->yaw);
    p.y+=shift*std::cos(r->yaw);
  }
}
// Clip only the elevated left mirror against the surveyed low rail. All
// object sweeps, wheels and unsurveyed segments still use the full outline.
template<class Pose> bool lowSide(const Pose & p,double x,double yaw)
{
  const auto & q=p.position;
  const auto * r=section(q.x+x*std::cos(yaw),q.y+x*std::sin(yaw),q.z,-2.45,-1.3);
  return r && std::cos(yaw-r->yaw)>.995;
}
}
