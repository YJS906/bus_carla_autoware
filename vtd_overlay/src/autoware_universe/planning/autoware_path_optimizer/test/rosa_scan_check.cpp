// Compile standalone (C++17). Feed measured x,y in rear-axle ROS coordinates.
#include <selfcar/trajectory_safety/rosa_contour.hpp>
#include <iostream>
#include <cassert>
int main()
{
  using namespace autoware::path_optimizer::rosa;
  struct Profile {
    double wheel_base_m=5.6301014, wheel_tread_m=2.61667973, front_overhang_m=1.67606342,
      rear_overhang_m=2.96652022,left_overhang_m=.78461315,right_overhang_m=.63895551,
      vehicle_height_m=4.25284815;
  } v;
  assert(matches(v));
  auto changed=v;
  changed.wheel_base_m=2.8;
  assert(!matches(changed));
  for (auto m : {0., .12, .27}) {
    auto poly=outline(v,m);
    assert(poly.size()==14);
    for (int i = -290; i <= 730; ++i) {
      const double x = i / 100.;
      for (int side : {-1, 1}) {
        const double y = side > 0 ? sides(x).first : sides(x).second;
        for (int dx : {-1, 0, 1}) {
          const double u = x + dx*m;
          bool covered = false;
          for (size_t j=1; j<poly.size(); ++j) {
            const auto [a,b] = poly[j-1];
            const auto [c,d] = poly[j];
            if ((c-a)*side <= 0 || (u-a)*(u-c)>0) continue;
            const double edge = b + (d-b)*(u-a)/(c-a);
            if (side*(edge-y) >= m-1e-9) covered=true;
          }
          assert(covered);
        }
      }
    }
    for (int j=0;j<=10000;j++) {
      const double alpha=j*6.28318530718/10000;
      for (int sign : {-1,1}) for (bool front : {false,true}) {
        const auto radius=front?.639:.66;
        const auto x=(front?v.wheel_base_m:0.)+radius*std::cos(alpha);
        const auto y=sign*(front?1.30834:1.11971)+radius*std::sin(alpha);
        assert(y<=sides(x).first && y>=sides(x).second);
      }
    }
  }
  double x,y;
  unsigned count=0;
  while(std::cin>>x>>y) {
    const auto [left,right]=sides(x);
    if (y>left || y<right || x < -v.rear_overhang_m || x>v.wheel_base_m+v.front_overhang_m) {
      std::cerr << x << " " << y << "\n";
      return 1;
    }
    ++count;
  }
  std::cout << count << " measured points checked\n";
  return count==0;
}
