#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>

#include "nav2_core/global_planner.hpp"

TEST(RRTStarPlannerPlugin, loads_from_pluginlib)
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader(
    "nav2_core", "nav2_core::GlobalPlanner");

  EXPECT_NO_THROW({
    auto planner = loader.createSharedInstance(
      "dog_nav2_rrtstar_planner/RRTStarPlanner");
    ASSERT_NE(planner, nullptr);
  });
}
