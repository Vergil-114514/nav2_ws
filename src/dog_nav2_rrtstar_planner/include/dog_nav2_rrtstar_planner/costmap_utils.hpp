#pragma once

#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace dog_nav2_rrtstar_planner
{

struct GridPoint
{
  unsigned int x;
  unsigned int y;
};

struct WorldPoint
{
  double x;
  double y;
};

bool worldToMap(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & point,
  GridPoint & cell);

WorldPoint mapToWorld(
  const nav2_costmap_2d::Costmap2D & costmap,
  const GridPoint & cell);

bool isCellFree(
  const nav2_costmap_2d::Costmap2D & costmap,
  const GridPoint & cell,
  unsigned char lethal_cost_threshold,
  bool allow_unknown);

bool isSegmentFree(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & start,
  const WorldPoint & end,
  double sample_resolution,
  unsigned char lethal_cost_threshold,
  bool allow_unknown);

std::vector<geometry_msgs::msg::PoseStamped> simplifyPath(
  const nav2_costmap_2d::Costmap2D & costmap,
  const std::vector<geometry_msgs::msg::PoseStamped> & input,
  double sample_resolution,
  unsigned char lethal_cost_threshold,
  bool allow_unknown);

}  // namespace dog_nav2_rrtstar_planner
