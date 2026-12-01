#include "../src/experimental/vehicle_stop_horizon.hpp"

#include <gtest/gtest.h>

namespace autoware::behavior_velocity_planner::experimental
{
TEST(VehicleStopHorizon, DefersOnlyLaterPassagesInFreshForecast)
{
  const auto defer = [](double entry, double age) {
    return can_defer_vehicle_passage(entry, age, 4.0, 1.961, -2.8, -5.0, 0.0);
  };
  EXPECT_FALSE(defer(3.0, 0.0));
  EXPECT_FALSE(defer(3.5, 0.0));
  EXPECT_FALSE(defer(4.0, 0.0));
  EXPECT_FALSE(defer(4.25, 0.25));
  EXPECT_TRUE(defer(4.26, 0.25));
  EXPECT_TRUE(defer(28.1, 0.1));
  EXPECT_FALSE(defer(28.1, 0.6));
  EXPECT_FALSE(defer(28.1, -0.1));
}

TEST(VehicleStopHorizon, PreservesStoppingLeadTimeAndDefault)
{
  EXPECT_FALSE(can_defer_vehicle_passage(4.1, 0.0, 4.0, 10.0, -2.8, -5.0, 0.1));
  EXPECT_FALSE(can_defer_vehicle_passage(28.1, 0.0, 0.0, 2.0, -2.8, -5.0, 0.0));
}
}  // namespace autoware::behavior_velocity_planner::experimental
