#include "dog_nav2_rrtstar_planner/costmap_utils.hpp"

#include <algorithm>
#include <cmath>

#include "nav2_costmap_2d/cost_values.hpp"

namespace dog_nav2_rrtstar_planner
{

bool worldToMap(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & point,
  GridPoint & cell)
{
  return costmap.worldToMap(point.x, point.y, cell.x, cell.y);
}

WorldPoint mapToWorld(
  const nav2_costmap_2d::Costmap2D & costmap,
  const GridPoint & cell)
{
  double wx = 0.0;
  double wy = 0.0;
  costmap.mapToWorld(cell.x, cell.y, wx, wy);
  return {wx, wy};
}

bool isCellFree(
  const nav2_costmap_2d::Costmap2D & costmap,
  const GridPoint & cell,
  unsigned char lethal_cost_threshold,
  bool allow_unknown)
{
  const auto cost = costmap.getCost(cell.x, cell.y);
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return allow_unknown;
  }

  return cost < lethal_cost_threshold;
}

bool isSegmentFree(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & start,
  const WorldPoint & end,
  double sample_resolution,
  unsigned char lethal_cost_threshold,
  bool allow_unknown)
{
  const double dx = end.x - start.x;
  const double dy = end.y - start.y;
  const double length = std::hypot(dx, dy);
  const int samples = std::max(1, static_cast<int>(std::ceil(length / sample_resolution)));

  for (int i = 0; i <= samples; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(samples);
    GridPoint cell{};
    if (!worldToMap(costmap, WorldPoint{start.x + dx * t, start.y + dy * t}, cell)) {
      return false;
    }
    if (!isCellFree(costmap, cell, lethal_cost_threshold, allow_unknown)) {
      return false;
    }
  }

  return true;
}

std::vector<geometry_msgs::msg::PoseStamped> simplifyPath(
  const nav2_costmap_2d::Costmap2D & costmap,
  const std::vector<geometry_msgs::msg::PoseStamped> & input,
  double sample_resolution,
  unsigned char lethal_cost_threshold,
  bool allow_unknown)
{
  if (input.size() <= 2) {
    return input;
  }

  std::vector<geometry_msgs::msg::PoseStamped> output;
  std::size_t anchor = 0;
  output.push_back(input.front());

  while (anchor < input.size() - 1) {
    std::size_t furthest = input.size() - 1;
    for (; furthest > anchor + 1; --furthest) {
      const WorldPoint start{
        input[anchor].pose.position.x,
        input[anchor].pose.position.y};
      const WorldPoint end{
        input[furthest].pose.position.x,
        input[furthest].pose.position.y};
      if (isSegmentFree(
          costmap, start, end, sample_resolution, lethal_cost_threshold, allow_unknown))
      {
        break;
      }
    }

    output.push_back(input[furthest]);
    anchor = furthest;
  }

  return output;
}

}  // namespace dog_nav2_rrtstar_planner
