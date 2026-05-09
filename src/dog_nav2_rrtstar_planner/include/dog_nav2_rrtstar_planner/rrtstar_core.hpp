#pragma once

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "dog_nav2_rrtstar_planner/costmap_utils.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace dog_nav2_rrtstar_planner
{

struct PlannerConfig
{
  double step_size{0.25};
  double goal_sample_rate{0.15};
  int max_iterations{2000};
  double max_planning_time{0.2};
  double rewire_radius{1.0};
  unsigned char lethal_cost_threshold{253};
  bool allow_unknown{false};
  double path_interpolation_resolution{0.05};
  double goal_tolerance{0.5};
  std::uint32_t random_seed{1u};
};

namespace detail
{

struct SearchNode
{
  WorldPoint point;
  double cost;
  std::size_t parent;
};

struct BucketKey
{
  int x;
  int y;

  bool operator==(const BucketKey & other) const
  {
    return x == other.x && y == other.y;
  }
};

struct BucketKeyHash
{
  std::size_t operator()(const BucketKey & key) const noexcept;
};

class SpatialBucketIndex
{
public:
  explicit SpatialBucketIndex(double bucket_size);

  bool isEnabled() const;

  void insert(
    std::size_t node_index,
    const WorldPoint & point);

  std::vector<std::size_t> queryNeighbors(
    const std::vector<SearchNode> & nodes,
    const WorldPoint & query,
    double radius) const;

  std::size_t findNearest(
    const std::vector<SearchNode> & nodes,
    const WorldPoint & query) const;

private:
  BucketKey toBucketKey(const WorldPoint & point) const;
  double minDistanceToBucket(
    const WorldPoint & query,
    const BucketKey & key) const;
  double minDistanceToNextRing(
    const WorldPoint & query,
    const BucketKey & center,
    int next_ring) const;

  double bucket_size_{0.0};
  bool has_bounds_{false};
  int min_bucket_x_{0};
  int max_bucket_x_{0};
  int min_bucket_y_{0};
  int max_bucket_y_{0};
  std::unordered_map<BucketKey, std::vector<std::size_t>, BucketKeyHash> buckets_;
};

void propagateDescendantCosts(
  std::vector<SearchNode> & nodes,
  std::size_t root_index);

bool recordGoalCandidate(
  std::size_t candidate_parent_index,
  double candidate_goal_cost,
  std::size_t & best_goal_parent_index,
  double & best_goal_cost);

bool isSampleTraversable(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & sample,
  const PlannerConfig & config);

bool shouldRejectSample(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & sample,
  bool use_goal_sample,
  const PlannerConfig & config);

}  // namespace detail

std::vector<WorldPoint> solveRRTStar(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & start,
  const WorldPoint & goal,
  const PlannerConfig & config);

}  // namespace dog_nav2_rrtstar_planner
