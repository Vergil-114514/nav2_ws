#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "dog_nav2_rrtstar_planner/rrtstar_core.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

using dog_nav2_rrtstar_planner::PlannerConfig;
using dog_nav2_rrtstar_planner::WorldPoint;

namespace
{

double pathLength(const std::vector<WorldPoint> & path)
{
  double total = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    total += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
  }
  return total;
}

}  // namespace

TEST(RRTStarCore, returns_directish_path_in_empty_map)
{
  nav2_costmap_2d::Costmap2D costmap(
    60, 60, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);

  PlannerConfig cfg;
  cfg.step_size = 0.25;
  cfg.goal_sample_rate = 0.25;
  cfg.max_iterations = 1500;
  cfg.max_planning_time = 0.2;
  cfg.rewire_radius = 0.75;
  cfg.lethal_cost_threshold = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  cfg.allow_unknown = false;
  cfg.path_interpolation_resolution = 0.05;
  cfg.goal_tolerance = 0.2;
  cfg.random_seed = 7u;

  const auto path = dog_nav2_rrtstar_planner::solveRRTStar(
    costmap, WorldPoint{0.5, 0.5}, WorldPoint{4.5, 4.5}, cfg);

  ASSERT_FALSE(path.empty());
  EXPECT_NEAR(path.front().x, 0.5, 0.25);
  EXPECT_NEAR(path.front().y, 0.5, 0.25);
  EXPECT_NEAR(path.back().x, 4.5, 0.25);
  EXPECT_NEAR(path.back().y, 4.5, 0.25);
}

TEST(RRTStarCore, routes_around_a_wall_with_a_gap)
{
  nav2_costmap_2d::Costmap2D costmap(
    80, 80, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);

  for (unsigned int y = 0; y < 80; ++y) {
    if (y < 35 || y > 45) {
      costmap.setCost(40, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }

  PlannerConfig cfg;
  cfg.step_size = 0.2;
  cfg.goal_sample_rate = 0.2;
  cfg.max_iterations = 2500;
  cfg.max_planning_time = 0.25;
  cfg.rewire_radius = 1.0;
  cfg.lethal_cost_threshold = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  cfg.allow_unknown = false;
  cfg.path_interpolation_resolution = 0.05;
  cfg.goal_tolerance = 0.2;
  cfg.random_seed = 11u;

  const auto path = dog_nav2_rrtstar_planner::solveRRTStar(
    costmap, WorldPoint{1.0, 4.0}, WorldPoint{7.0, 4.0}, cfg);

  ASSERT_FALSE(path.empty());
  bool crossed_gap_band = false;
  for (const auto & pt : path) {
    if (pt.x > 3.8 && pt.x < 4.2 && pt.y > 3.5 && pt.y < 4.5) {
      crossed_gap_band = true;
      break;
    }
  }
  EXPECT_TRUE(crossed_gap_band);
}

TEST(RRTStarCore, uses_nearby_reachable_goal_when_exact_goal_is_blocked)
{
  nav2_costmap_2d::Costmap2D costmap(
    40, 40, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  costmap.setCost(30, 30, nav2_costmap_2d::LETHAL_OBSTACLE);

  PlannerConfig cfg;
  cfg.step_size = 0.2;
  cfg.goal_sample_rate = 0.2;
  cfg.max_iterations = 1200;
  cfg.max_planning_time = 0.15;
  cfg.rewire_radius = 0.8;
  cfg.lethal_cost_threshold = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  cfg.allow_unknown = false;
  cfg.path_interpolation_resolution = 0.05;
  cfg.goal_tolerance = 0.35;
  cfg.random_seed = 19u;

  const auto path = dog_nav2_rrtstar_planner::solveRRTStar(
    costmap, WorldPoint{0.5, 0.5}, WorldPoint{3.0, 3.0}, cfg);

  ASSERT_FALSE(path.empty());
  EXPECT_LT(std::hypot(path.back().x - 3.0, path.back().y - 3.0), cfg.goal_tolerance + 1e-6);
  EXPECT_FALSE(path.back().x == 3.0 && path.back().y == 3.0);
}

TEST(RRTStarCore, returns_empty_when_goal_cell_is_blocked_and_no_tolerance_is_allowed)
{
  nav2_costmap_2d::Costmap2D costmap(
    40, 40, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  costmap.setCost(30, 30, nav2_costmap_2d::LETHAL_OBSTACLE);

  PlannerConfig cfg;
  cfg.step_size = 0.2;
  cfg.goal_sample_rate = 0.2;
  cfg.max_iterations = 1200;
  cfg.max_planning_time = 0.15;
  cfg.rewire_radius = 0.8;
  cfg.lethal_cost_threshold = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  cfg.allow_unknown = false;
  cfg.path_interpolation_resolution = 0.05;
  cfg.goal_tolerance = 0.0;
  cfg.random_seed = 19u;

  const auto path = dog_nav2_rrtstar_planner::solveRRTStar(
    costmap, WorldPoint{0.5, 0.5}, WorldPoint{3.0, 3.0}, cfg);

  EXPECT_TRUE(path.empty());
}

TEST(RRTStarCore, propagates_rewired_costs_to_descendants)
{
  std::vector<dog_nav2_rrtstar_planner::detail::SearchNode> nodes{
    {WorldPoint{0.0, 0.0}, 0.0, 0u},
    {WorldPoint{1.0, 0.0}, 1.0, 0u},
    {WorldPoint{2.0, 0.0}, 5.0, 1u},
    {WorldPoint{3.0, 0.0}, 9.0, 2u},
  };

  nodes[1].cost = 0.5;
  dog_nav2_rrtstar_planner::detail::propagateDescendantCosts(nodes, 1u);

  EXPECT_DOUBLE_EQ(nodes[2].cost, 1.5);
  EXPECT_DOUBLE_EQ(nodes[3].cost, 2.5);
}

TEST(RRTStarCore, returns_goal_once_when_tree_node_lands_exactly_on_goal)
{
  nav2_costmap_2d::Costmap2D costmap(
    30, 30, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);

  PlannerConfig cfg;
  cfg.step_size = 0.5;
  cfg.goal_sample_rate = 1.0;
  cfg.max_iterations = 5;
  cfg.max_planning_time = 0.05;
  cfg.rewire_radius = 0.75;
  cfg.lethal_cost_threshold = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  cfg.allow_unknown = false;
  cfg.path_interpolation_resolution = 0.05;
  cfg.goal_tolerance = 0.5;
  cfg.random_seed = 3u;

  const auto path = dog_nav2_rrtstar_planner::solveRRTStar(
    costmap, WorldPoint{0.5, 0.5}, WorldPoint{1.0, 0.5}, cfg);

  ASSERT_EQ(path.size(), 2u);
  EXPECT_DOUBLE_EQ(path.front().x, 0.5);
  EXPECT_DOUBLE_EQ(path.front().y, 0.5);
  EXPECT_DOUBLE_EQ(path.back().x, 1.0);
  EXPECT_DOUBLE_EQ(path.back().y, 0.5);
}

TEST(RRTStarCore, longer_budget_finds_a_cheaper_goal_connected_path)
{
  nav2_costmap_2d::Costmap2D costmap(
    60, 60, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);

  PlannerConfig short_cfg;
  short_cfg.step_size = 0.25;
  short_cfg.goal_sample_rate = 0.2;
  short_cfg.max_iterations = 120;
  short_cfg.max_planning_time = 1.0;
  short_cfg.rewire_radius = 0.9;
  short_cfg.lethal_cost_threshold = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  short_cfg.allow_unknown = false;
  short_cfg.path_interpolation_resolution = 0.05;
  short_cfg.goal_tolerance = 0.2;
  short_cfg.random_seed = 7u;

  PlannerConfig long_cfg = short_cfg;
  long_cfg.max_iterations = 1600;

  const auto short_path = dog_nav2_rrtstar_planner::solveRRTStar(
    costmap, WorldPoint{0.5, 0.5}, WorldPoint{4.5, 4.5}, short_cfg);
  const auto long_path = dog_nav2_rrtstar_planner::solveRRTStar(
    costmap, WorldPoint{0.5, 0.5}, WorldPoint{4.5, 4.5}, long_cfg);

  ASSERT_FALSE(short_path.empty());
  ASSERT_FALSE(long_path.empty());
  EXPECT_LT(pathLength(long_path), pathLength(short_path));
}

TEST(RRTStarCore, records_first_goal_candidate_as_current_best)
{
  std::size_t best_goal_parent_index = std::numeric_limits<std::size_t>::max();
  double best_goal_cost = std::numeric_limits<double>::infinity();

  const bool updated = dog_nav2_rrtstar_planner::detail::recordGoalCandidate(
    1u,
    2.0,
    best_goal_parent_index,
    best_goal_cost);

  EXPECT_TRUE(updated);
  EXPECT_EQ(best_goal_parent_index, 1u);
  EXPECT_DOUBLE_EQ(best_goal_cost, 2.0);
}

TEST(RRTStarCore, promotes_a_cheaper_later_goal_candidate)
{
  std::size_t best_goal_parent_index = std::numeric_limits<std::size_t>::max();
  double best_goal_cost = std::numeric_limits<double>::infinity();

  EXPECT_TRUE(dog_nav2_rrtstar_planner::detail::recordGoalCandidate(
    1u,
    4.0,
    best_goal_parent_index,
    best_goal_cost));

  EXPECT_TRUE(dog_nav2_rrtstar_planner::detail::recordGoalCandidate(
    2u,
    2.5,
    best_goal_parent_index,
    best_goal_cost));

  EXPECT_EQ(best_goal_parent_index, 2u);
  EXPECT_DOUBLE_EQ(best_goal_cost, 2.5);
}

TEST(RRTStarCore, ignores_a_more_expensive_later_goal_candidate)
{
  std::size_t best_goal_parent_index = std::numeric_limits<std::size_t>::max();
  double best_goal_cost = std::numeric_limits<double>::infinity();

  EXPECT_TRUE(dog_nav2_rrtstar_planner::detail::recordGoalCandidate(
    1u,
    2.0,
    best_goal_parent_index,
    best_goal_cost));

  EXPECT_FALSE(dog_nav2_rrtstar_planner::detail::recordGoalCandidate(
    3u,
    5.0,
    best_goal_parent_index,
    best_goal_cost));

  EXPECT_EQ(best_goal_parent_index, 1u);
  EXPECT_DOUBLE_EQ(best_goal_cost, 2.0);
}

TEST(RRTStarCore, reports_a_free_sample_as_traversable)
{
  nav2_costmap_2d::Costmap2D costmap(
    20, 20, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);

  PlannerConfig cfg;
  cfg.lethal_cost_threshold = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  cfg.allow_unknown = false;

  EXPECT_TRUE(dog_nav2_rrtstar_planner::detail::isSampleTraversable(
    costmap, WorldPoint{0.5, 0.5}, cfg));
}

TEST(RRTStarCore, rejects_a_blocked_sample_before_expansion)
{
  nav2_costmap_2d::Costmap2D costmap(
    20, 20, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  costmap.setCost(5, 5, nav2_costmap_2d::LETHAL_OBSTACLE);

  PlannerConfig cfg;
  cfg.lethal_cost_threshold = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  cfg.allow_unknown = false;

  EXPECT_FALSE(dog_nav2_rrtstar_planner::detail::isSampleTraversable(
    costmap, WorldPoint{0.55, 0.55}, cfg));
}

TEST(RRTStarCore, rejects_a_blocked_random_sample_before_expansion)
{
  nav2_costmap_2d::Costmap2D costmap(
    20, 20, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  costmap.setCost(5, 5, nav2_costmap_2d::LETHAL_OBSTACLE);

  PlannerConfig cfg;
  cfg.lethal_cost_threshold = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  cfg.allow_unknown = false;

  EXPECT_TRUE(dog_nav2_rrtstar_planner::detail::shouldRejectSample(
    costmap, WorldPoint{0.55, 0.55}, false, cfg));
}

TEST(RRTStarCore, keeps_goal_biased_sample_out_of_early_rejection)
{
  nav2_costmap_2d::Costmap2D costmap(
    20, 20, 0.1, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  costmap.setCost(5, 5, nav2_costmap_2d::LETHAL_OBSTACLE);

  PlannerConfig cfg;
  cfg.lethal_cost_threshold = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  cfg.allow_unknown = false;

  EXPECT_FALSE(dog_nav2_rrtstar_planner::detail::shouldRejectSample(
    costmap, WorldPoint{0.55, 0.55}, true, cfg));
}
