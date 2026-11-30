// Copyright 2026 Autoware contributors
// Licensed under the Apache License, Version 2.0.
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/reference_envelope.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/footprints.hpp"
#include <autoware_utils/geometry/geometry.hpp>
#include <boost/geometry/algorithms/area.hpp>
#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/difference.hpp>
#include <boost/geometry/algorithms/intersection.hpp>
#include <boost/geometry/algorithms/is_valid.hpp>
#include <boost/geometry/strategies/strategies.hpp>
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <cmath>

using namespace autoware::behavior_path_planner::drivable_area_expansion;
namespace bg = boost::geometry;
namespace
{
Point point(double x, double y) { Point p; p.x=x; p.y=y; return p; }
Pose pose(double x, double y, double yaw=0.)
{
  Pose p; p.position=point(x,y); p.orientation=autoware_utils::create_quaternion_from_yaw(yaw); return p;
}
Polygon2d rectangle(double x0, double y0, double x1, double y1)
{
  Polygon2d p; p.outer()={{x0,y0},{x0,y1},{x1,y1},{x1,y0},{x0,y0}}; bg::correct(p); return p;
}
Polygon2d corridor(const std::vector<Point> & left, const std::vector<Point> & right)
{
  Polygon2d p;
  for (const auto & v : left) p.outer().emplace_back(v.x,v.y);
  for (auto it=right.rbegin();it!=right.rend();++it) p.outer().emplace_back(it->x,it->y);
  bg::correct(p); return p;
}
double missing_area(const Polygon2d & shape, const Polygon2d & region)
{
  MultiPolygon2d outside; bg::difference(shape,region,outside); return bg::area(outside);
}
}  // namespace

TEST(ReferenceEnvelope, PreservesRoadCeiling)
{
  std::vector<Point> bound{point(0,2),point(20,2)}, road{point(0,3),point(20,3)};
  std::vector<Pose> path{pose(0,0),pose(20,0)};
  ASSERT_TRUE(preserve_free_reference_envelope(bound,road,path,{rectangle(-2,-4,25,4)},{}));
  const auto result=corridor(bound,{point(0,0),point(20,0)});
  EXPECT_GT(bg::area(result),59.99);
  EXPECT_LE(bg::area(result),60.);
  EXPECT_LT(missing_area(result,rectangle(0,0,20,3)),1e-9);
}

TEST(ReferenceEnvelope, NeverFillsExcludedObstacleHole)
{
  std::vector<Point> bound{point(0,2),point(20,2)}, road{point(0,3),point(20,3)};
  const auto before=bound;
  std::vector<Pose> path{pose(0,0),pose(20,0)};
  const auto obstacle=rectangle(10,2.4,12,2.8);
  EXPECT_FALSE(preserve_free_reference_envelope(bound,road,path,{rectangle(-2,-4,25,4)},{obstacle}));
  EXPECT_EQ(bound,before);
}

TEST(ReferenceEnvelope, OffsetEgoEnvelopeOnlyRestoresUnoccupiedRoad)
{
  const std::vector<Pose> path{pose(0,0),pose(20,0)};
  const std::vector<Point> road{point(0,3),point(20,3)};
  const auto body = rectangle(-2,-1,4,1);
  const auto shifted = create_footprint(pose(10,2.5),body);
  for (const bool occupied : {false,true}) {
    std::vector<Point> bound{point(0,2),point(20,2)};
    const auto before=corridor(bound,{point(0,0),point(20,0)});
    const auto obstacle=rectangle(10,2.5,12,4);
    MultiPolygon2d objects;
    if (occupied) objects.push_back(obstacle);
    ASSERT_TRUE(preserve_free_reference_envelope(bound,road,path,{shifted},objects));
    const auto after=corridor(bound,{point(0,0),point(20,0)});
    EXPECT_GT(bg::area(after),bg::area(before));
    EXPECT_LT(missing_area(after,rectangle(0,0,20,3)),1e-9);
    // Even an ego envelope outside the road never legalizes its off-road part.
    EXPECT_GT(missing_area(shifted,after),2.9);
    if (occupied) {
      MultiPolygon2d overlap;
      bg::intersection(after,obstacle,overlap);
      EXPECT_LT(bg::area(overlap),1e-9);
    }
  }
}

TEST(ReferenceEnvelope, PreservesExistingObstacleExclusionAtBoundary)
{
  std::vector<Pose> path{pose(0,0),pose(20,0)};
  for (const double bottom : {1.8, 2.4}) {
    std::vector<Point> bound{point(0,2),point(20,2)}, road{point(0,3),point(20,3)};
    const auto original=corridor(bound,{point(0,0),point(20,0)});
    const auto obstacle=rectangle(8,bottom,12,4);
    ASSERT_TRUE(preserve_free_reference_envelope(bound,road,path,{rectangle(-2,-4,25,4)},{obstacle}));
    const auto after=corridor(bound,{point(0,0),point(20,0)});
    MultiPolygon2d old_overlap,new_overlap,increase;
    bg::intersection(original,obstacle,old_overlap);
    bg::intersection(after,obstacle,new_overlap);
    bg::difference(new_overlap,old_overlap,increase);
    EXPECT_TRUE(increase.empty());
    EXPECT_GT(bg::area(after),bg::area(original));
  }
}

TEST(ReferenceEnvelope, RecordedCrossingBehindBusDoesNotPinchFreeReferenceBody)
{
  const auto file=std::filesystem::path(__FILE__).parent_path().parent_path()/"test_data/reference_envelope_969.csv";
  std::ifstream input(file); ASSERT_TRUE(input.good());
  std::map<std::string,std::vector<Point>> bounds;
  std::map<int,Polygon2d> objects;
  std::vector<Pose> path; Pose ego;
  std::string line;
  while (std::getline(input,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream row(line); std::string key; int id; double x,y,z=0;
    row>>key>>id>>x>>y; row>>z;
    if(key=="P") path.push_back(pose(x,y,z));
    else if(key=="E") ego=pose(x,y,z);
    else if(key=="U") objects[id].outer().emplace_back(x,y);
    else { auto p=point(x,y);p.z=z;bounds[key].push_back(p); }
  }
  MultiPolygon2d predictions;
  for(auto & pair:objects) { bg::correct(pair.second);predictions.push_back(pair.second); }
  const auto actual=create_footprint(ego,rectangle(-2.96652,-1.947295,7.306165,2.092953));
  const auto before=corridor(bounds["DL"],bounds["DR"]);
  ASSERT_TRUE(bg::is_valid(before));
  ASSERT_GT(missing_area(actual,before),.1);
  MultiPolygon2d reference;
  const auto base=rectangle(-2.96652,-2.947295,7.806165,3.092953);
  for(const auto & p:path) {
    if(autoware_utils::calc_distance2d(p,ego)<30.) reference.push_back(create_footprint(p,base));
  }
  preserve_free_reference_envelope(bounds["DL"],bounds["SL"],path,reference,predictions);
  ASSERT_TRUE(preserve_free_reference_envelope(bounds["DR"],bounds["SR"],path,reference,predictions));
  const auto after=corridor(bounds["DL"],bounds["DR"]);
  const auto road=corridor(bounds["SL"],bounds["SR"]);
  ASSERT_TRUE(bg::is_valid(after));
  EXPECT_LT(missing_area(actual,after),1e-8);
  EXPECT_LT(missing_area(before,after),1e-8);
  MultiPolygon2d added; bg::difference(after,before,added);
  for(const auto & part:added) {
    EXPECT_LT(missing_area(part,road),1e-8);
  }
  for(const auto & object:predictions) {
    MultiPolygon2d old_overlap,new_overlap,increase;
    bg::intersection(before,object,old_overlap);
    bg::intersection(after,object,new_overlap);
    bg::difference(new_overlap,old_overlap,increase);
    EXPECT_TRUE(increase.empty());
  }
}

TEST(ReferenceEnvelope, DisconnectedProposalIsDiscardedWithoutFillingItsGap)
{
  std::vector<Point> bound{point(0,2),point(20,2)}, road{point(0,4),point(20,4)};
  std::vector<Pose> path{pose(0,0),pose(20,0)};
  ASSERT_TRUE(preserve_free_reference_envelope(bound,road,path,
    {rectangle(1,1,5,3),rectangle(10,3,12,3.5)},{}));
  const auto result=corridor(bound,{point(0,0),point(20,0)});
  EXPECT_GT(bg::area(result),43.9);
  EXPECT_LT(bg::area(result),44.);
  MultiPolygon2d island;
  bg::intersection(result,rectangle(10,2.1,12,3.5),island);
  EXPECT_TRUE(island.empty());
}

TEST(ReferenceEnvelope, RecordedFreeCurrentBodyRemainsWithinRoadAndExclusions)
{
  for (const auto * filename : {"reference_island_74.csv", "reference_local_77.csv", "reference_local_371.csv", "reference_roundoff_369.csv"}) {
  SCOPED_TRACE(filename);
  const auto file=std::filesystem::path(__FILE__).parent_path().parent_path()/
    "test_data" / filename;
  std::ifstream input(file); ASSERT_TRUE(input.good());
  std::map<char,std::vector<Point>> points;
  std::map<char,std::map<size_t,Polygon2d>> polygons;
  Pose ego; std::string line;
  while(std::getline(input,line)) {
    if(line.empty() || line.front()=='#') continue;
    std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);
    char kind;row>>kind;
    if(kind=='B' || kind=='V') {
      size_t i;double x,y;row>>i>>x>>y; ASSERT_FALSE(row.fail());
      polygons[kind][i].outer().emplace_back(x,y);
    } else if(kind=='E') {
      row>>ego.position.x>>ego.position.y>>ego.position.z>>ego.orientation.x>>
        ego.orientation.y>>ego.orientation.z>>ego.orientation.w;
      ASSERT_FALSE(row.fail());
    } else {
      Point p;row>>p.x>>p.y>>p.z;ASSERT_FALSE(row.fail());points[kind].push_back(p);
    }
  }
  std::vector<Pose> path;
  for(const auto & p:points['P']) {Pose v;v.position=p;path.push_back(v);}
  MultiPolygon2d objects,refs;
  for(const auto & item:polygons['B']) objects.push_back(item.second);
  for(const auto & item:polygons['V']) refs.push_back(item.second);
  auto left=points['L'];
  const auto before=corridor(left,points['f']);
  const auto road=corridor(points['C'],points['c']);
  const auto body=create_footprint(ego,rectangle(-2.96652,-1.947295,7.306165,2.092953));
  ASSERT_GT(missing_area(body,before),.2);
  bool restored=preserve_free_reference_envelope(left,points['C'],path,refs,objects);
  if (!restored) {
    const auto local=create_footprint(ego,rectangle(-3.4665202237590655,-2.947295,7.806165,3.092953));
    restored=preserve_free_reference_envelope(left,points['C'],path,{local},objects);
  }
  ASSERT_TRUE(restored);
  const auto after=corridor(left,points['f']);
  ASSERT_TRUE(bg::is_valid(after));
  EXPECT_LT(missing_area(body,after),1e-8);
  EXPECT_LT(missing_area(before,after),1e-8);
  MultiPolygon2d added;bg::difference(after,before,added);
  for(const auto & p:added) EXPECT_LT(missing_area(p,road),1e-8);
  for(const auto & object:objects) {
    MultiPolygon2d old_overlap,new_overlap,increase;
    bg::intersection(before,object,old_overlap);
    bg::intersection(after,object,new_overlap);
    bg::difference(new_overlap,old_overlap,increase);
    EXPECT_TRUE(increase.empty() || has_no_new_object_overlap_exact(before,after,object));
  }
}
}

TEST(ReferenceEnvelope, ExactExclusionRejectsEvenOneUlpOfRealNewOverlap)
{
  const auto original=rectangle(0,0,1,1);
  const auto object=rectangle(0,0,2,1);
  EXPECT_FALSE(has_no_new_object_overlap_exact(
    original,rectangle(0,0,std::nextafter(1.,2.),1),object));
  EXPECT_FALSE(has_no_new_object_overlap_exact(original,rectangle(0,0,1.1,1),object));
}

TEST(ReferenceEnvelope, ExactExclusionAllowsOnlyUnchangedOccupiedRegion)
{
  const auto original=rectangle(0,0,1,1);
  const auto object=rectangle(0,0,2,1);
  EXPECT_TRUE(has_no_new_object_overlap_exact(original,original,object));
  EXPECT_TRUE(has_no_new_object_overlap_exact(original,rectangle(0,0,1,2),object));
}

TEST(ReferenceEnvelope, ExactExclusionRejectsInvalidInput)
{
  auto invalid=rectangle(0,0,1,1);
  invalid.outer()={{0,0},{1,1},{0,1},{1,0},{0,0}};
  EXPECT_FALSE(has_no_new_object_overlap_exact(invalid,rectangle(0,0,2,2),rectangle(1,1,3,3)));
}
