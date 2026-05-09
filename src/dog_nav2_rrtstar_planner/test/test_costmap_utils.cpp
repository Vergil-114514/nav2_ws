#include <gtest/gtest.h>

#include "dog_nav2_rrtstar_planner/costmap_utils.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

using dog_nav2_rrtstar_planner::GridPoint;
using dog_nav2_rrtstar_planner::WorldPoint;

TEST(CostmapUtils, converts_world_points_to_cells)
{
  nav2_costmap_2d::Costmap2D costmap(
    20, 20, 0.5, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);

  GridPoint cell{};
  ASSERT_TRUE(dog_nav2_rrtstar_planner::worldToMap(costmap, WorldPoint{1.0, 1.0}, cell));
  EXPECT_EQ(cell.x, 2u);
  EXPECT_EQ(cell.y, 2u);
}

TEST(CostmapUtils, rejects_lethal_cells)
{
  nav2_costmap_2d::Costmap2D costmap(
    10, 10, 0.5, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  costmap.setCost(4, 4, nav2_costmap_2d::LETHAL_OBSTACLE);

  EXPECT_FALSE(
    dog_nav2_rrtstar_planner::isCellFree(
      costmap, GridPoint{4u, 4u}, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE, false));
}

TEST(CostmapUtils, reports_blocked_segments)
{
  nav2_costmap_2d::Costmap2D costmap(
    20, 20, 0.5, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  costmap.setCost(5, 5, nav2_costmap_2d::LETHAL_OBSTACLE);

  EXPECT_FALSE(
    dog_nav2_rrtstar_planner::isSegmentFree(
      costmap,
      WorldPoint{0.5, 0.5},
      WorldPoint{3.0, 3.0},
      0.1,
      nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE,
      false));
}

TEST(CostmapUtils, simplifies_collinear_path_when_line_of_sight_exists)
{
  nav2_costmap_2d::Costmap2D costmap(
    40, 40, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);

  geometry_msgs::msg::PoseStamped a;
  geometry_msgs::msg::PoseStamped b;
  geometry_msgs::msg::PoseStamped c;
  a.pose.position.x = 0.1;
  a.pose.position.y = 0.1;
  b.pose.position.x = 1.0;
  b.pose.position.y = 1.0;
  c.pose.position.x = 2.0;
  c.pose.position.y = 2.0;

  const auto simplified = dog_nav2_rrtstar_planner::simplifyPath(
    costmap, {a, b, c}, 0.05, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE, false);

  ASSERT_EQ(simplified.size(), 2u);
  EXPECT_DOUBLE_EQ(simplified.front().pose.position.x, 0.1);
  EXPECT_DOUBLE_EQ(simplified.back().pose.position.x, 2.0);
}
