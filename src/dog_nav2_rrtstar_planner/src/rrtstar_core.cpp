#include "dog_nav2_rrtstar_planner/rrtstar_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <vector>

namespace dog_nav2_rrtstar_planner
{

std::size_t detail::BucketKeyHash::operator()(const BucketKey & key) const noexcept
{
  const auto hx = std::hash<int>{}(key.x);
  const auto hy = std::hash<int>{}(key.y);
  return hx ^ (hy + 0x9e3779b9 + (hx << 6) + (hx >> 2));
}

detail::SpatialBucketIndex::SpatialBucketIndex(double bucket_size)
: bucket_size_(bucket_size)
{
}

bool detail::SpatialBucketIndex::isEnabled() const
{
  return bucket_size_ > 0.0;
}

namespace
{

double distance(const WorldPoint & a, const WorldPoint & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

double goalCostLowerBound(
  double cost_to_node,
  const WorldPoint & node_point,
  const WorldPoint & goal_point)
{
  return cost_to_node + distance(node_point, goal_point);
}

WorldPoint steer(const WorldPoint & from, const WorldPoint & toward, double step_size)
{
  const double d = distance(from, toward);
  if (d <= step_size) {
    return toward;
  }

  const double scale = step_size / d;
  return {
    from.x + (toward.x - from.x) * scale,
    from.y + (toward.y - from.y) * scale};
}

bool resolveGoalPoint(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & requested_goal,
  const PlannerConfig & config,
  WorldPoint & resolved_goal)
{
  GridPoint goal_cell{};
  if (!worldToMap(costmap, requested_goal, goal_cell)) {
    return false;
  }

  if (isCellFree(costmap, goal_cell, config.lethal_cost_threshold, config.allow_unknown)) {
    resolved_goal = requested_goal;
    return true;
  }

  if (config.goal_tolerance <= 0.0) {
    return false;
  }

  const double resolution = costmap.getResolution();
  const int radius_in_cells = static_cast<int>(std::ceil(config.goal_tolerance / resolution));
  double best_distance = std::numeric_limits<double>::max();
  bool found = false;

  const int goal_x = static_cast<int>(goal_cell.x);
  const int goal_y = static_cast<int>(goal_cell.y);

  for (int dy = -radius_in_cells; dy <= radius_in_cells; ++dy) {
    for (int dx = -radius_in_cells; dx <= radius_in_cells; ++dx) {
      const int nx = goal_x + dx;
      const int ny = goal_y + dy;
      if (nx < 0 || ny < 0 ||
          nx >= static_cast<int>(costmap.getSizeInCellsX()) ||
          ny >= static_cast<int>(costmap.getSizeInCellsY()))
      {
        continue;
      }

      GridPoint candidate_cell{
        static_cast<unsigned int>(nx),
        static_cast<unsigned int>(ny)};
      const WorldPoint candidate_goal = mapToWorld(costmap, candidate_cell);
      const double requested_distance = distance(candidate_goal, requested_goal);
      if (requested_distance > config.goal_tolerance) {
        continue;
      }

      if (!isCellFree(
            costmap, candidate_cell, config.lethal_cost_threshold, config.allow_unknown))
      {
        continue;
      }

      if (requested_distance < best_distance) {
        best_distance = requested_distance;
        resolved_goal = candidate_goal;
        found = true;
      }
    }
  }

  return found;
}

}  // namespace

detail::BucketKey detail::SpatialBucketIndex::toBucketKey(const WorldPoint & point) const
{
  return BucketKey{
    static_cast<int>(std::floor(point.x / bucket_size_)),
    static_cast<int>(std::floor(point.y / bucket_size_))};
}

double detail::SpatialBucketIndex::minDistanceToBucket(
  const WorldPoint & query,
  const BucketKey & key) const
{
  const double min_x = static_cast<double>(key.x) * bucket_size_;
  const double max_x = min_x + bucket_size_;
  const double min_y = static_cast<double>(key.y) * bucket_size_;
  const double max_y = min_y + bucket_size_;

  const double dx =
    query.x < min_x ? min_x - query.x : (query.x > max_x ? query.x - max_x : 0.0);
  const double dy =
    query.y < min_y ? min_y - query.y : (query.y > max_y ? query.y - max_y : 0.0);

  return std::hypot(dx, dy);
}

double detail::SpatialBucketIndex::minDistanceToNextRing(
  const WorldPoint & query,
  const BucketKey & center,
  int next_ring) const
{
  double best = std::numeric_limits<double>::infinity();

  for (int dy = -next_ring; dy <= next_ring; ++dy) {
    for (int dx = -next_ring; dx <= next_ring; ++dx) {
      if (std::max(std::abs(dx), std::abs(dy)) != next_ring) {
        continue;
      }

      best = std::min(
        best,
        minDistanceToBucket(
          query,
          BucketKey{center.x + dx, center.y + dy}));
    }
  }

  return best;
}

void detail::SpatialBucketIndex::insert(
  std::size_t node_index,
  const WorldPoint & point)
{
  if (!isEnabled()) {
    return;
  }

  const BucketKey key = toBucketKey(point);
  buckets_[key].push_back(node_index);

  if (!has_bounds_) {
    min_bucket_x_ = max_bucket_x_ = key.x;
    min_bucket_y_ = max_bucket_y_ = key.y;
    has_bounds_ = true;
    return;
  }

  min_bucket_x_ = std::min(min_bucket_x_, key.x);
  max_bucket_x_ = std::max(max_bucket_x_, key.x);
  min_bucket_y_ = std::min(min_bucket_y_, key.y);
  max_bucket_y_ = std::max(max_bucket_y_, key.y);
}

std::vector<std::size_t> detail::SpatialBucketIndex::queryNeighbors(
  const std::vector<SearchNode> & nodes,
  const WorldPoint & query,
  double radius) const
{
  if (!isEnabled()) {
    return {};
  }

  const BucketKey center = toBucketKey(query);
  const int span = static_cast<int>(std::ceil(radius / bucket_size_));
  std::vector<std::size_t> result;

  for (int dy = -span; dy <= span; ++dy) {
    for (int dx = -span; dx <= span; ++dx) {
      const BucketKey key{center.x + dx, center.y + dy};
      const auto bucket_it = buckets_.find(key);
      if (bucket_it == buckets_.end()) {
        continue;
      }

      for (const auto idx : bucket_it->second) {
        if (distance(nodes[idx].point, query) <= radius) {
          result.push_back(idx);
        }
      }
    }
  }

  return result;
}

std::size_t detail::SpatialBucketIndex::findNearest(
  const std::vector<SearchNode> & nodes,
  const WorldPoint & query) const
{
  if (!isEnabled() || nodes.empty()) {
    return std::numeric_limits<std::size_t>::max();
  }

  const BucketKey center = toBucketKey(query);
  std::size_t best_index = std::numeric_limits<std::size_t>::max();
  double best_dist = std::numeric_limits<double>::infinity();

  for (int ring = 0;; ++ring) {
    for (int dy = -ring; dy <= ring; ++dy) {
      for (int dx = -ring; dx <= ring; ++dx) {
        if (std::max(std::abs(dx), std::abs(dy)) != ring) {
          continue;
        }

        const BucketKey key{center.x + dx, center.y + dy};
        const auto bucket_it = buckets_.find(key);
        if (bucket_it == buckets_.end()) {
          continue;
        }

        for (const auto idx : bucket_it->second) {
          const double d = distance(nodes[idx].point, query);
          if (d < best_dist) {
            best_dist = d;
            best_index = idx;
          }
        }
      }
    }

    if (best_index != std::numeric_limits<std::size_t>::max()) {
      const double next_ring_lower_bound = minDistanceToNextRing(query, center, ring + 1);
      if (best_dist <= next_ring_lower_bound) {
        return best_index;
      }
    }

    if (has_bounds_ &&
        center.x - ring <= min_bucket_x_ &&
        center.x + ring >= max_bucket_x_ &&
        center.y - ring <= min_bucket_y_ &&
        center.y + ring >= max_bucket_y_)
    {
      return best_index;
    }
  }
}

void detail::propagateDescendantCosts(
  std::vector<detail::SearchNode> & nodes,
  std::size_t root_index)
{
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    if (i == root_index || nodes[i].parent != root_index) {
      continue;
    }

    nodes[i].cost = nodes[root_index].cost + distance(nodes[root_index].point, nodes[i].point);
    propagateDescendantCosts(nodes, i);
  }
}

bool detail::recordGoalCandidate(
  std::size_t candidate_parent_index,
  double candidate_goal_cost,
  std::size_t & best_goal_parent_index,
  double & best_goal_cost)
{
  if (candidate_goal_cost >= best_goal_cost) {
    return false;
  }

  best_goal_parent_index = candidate_parent_index;
  best_goal_cost = candidate_goal_cost;
  return true;
}

bool detail::isSampleTraversable(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & sample,
  const PlannerConfig & config)
{
  GridPoint cell{};
  if (!worldToMap(costmap, sample, cell)) {
    return false;
  }

  return isCellFree(
    costmap,
    cell,
    config.lethal_cost_threshold,
    config.allow_unknown);
}

bool detail::shouldRejectSample(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & sample,
  bool use_goal_sample,
  const PlannerConfig & config)
{
  if (use_goal_sample) {
    return false;
  }

  return !isSampleTraversable(costmap, sample, config);
}

std::vector<WorldPoint> solveRRTStar(
  const nav2_costmap_2d::Costmap2D & costmap,
  const WorldPoint & start,
  const WorldPoint & goal,
  const PlannerConfig & config)
{
  GridPoint start_cell{};
  if (!worldToMap(costmap, start, start_cell)) {
    return {};
  }
  if (!isCellFree(costmap, start_cell, config.lethal_cost_threshold, config.allow_unknown)) {
    return {};
  }

  WorldPoint resolved_goal{};
  if (!resolveGoalPoint(costmap, goal, config, resolved_goal)) {
    return {};
  }

  const double derived_bucket_size = std::max(
    {config.rewire_radius, config.step_size, costmap.getResolution()});

  std::mt19937 rng(config.random_seed);
  std::uniform_real_distribution<double> x_dist(
    costmap.getOriginX(), costmap.getOriginX() + costmap.getSizeInMetersX());
  std::uniform_real_distribution<double> y_dist(
    costmap.getOriginY(), costmap.getOriginY() + costmap.getSizeInMetersY());
  std::uniform_real_distribution<double> prob(0.0, 1.0);

  std::vector<detail::SearchNode> nodes;
  nodes.push_back(detail::SearchNode{start, 0.0, 0u});

  detail::SpatialBucketIndex bucket_index(derived_bucket_size);
  bucket_index.insert(0u, start);

  std::size_t best_goal_parent_index = std::numeric_limits<std::size_t>::max();
  double best_goal_cost = std::numeric_limits<double>::infinity();

  const auto deadline =
    std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(config.max_planning_time));

  for (int iter = 0; iter < config.max_iterations; ++iter) {
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }

    const bool use_goal_sample = prob(rng) < config.goal_sample_rate;
    const WorldPoint sample = use_goal_sample
      ? resolved_goal
      : WorldPoint{x_dist(rng), y_dist(rng)};

    if (detail::shouldRejectSample(costmap, sample, use_goal_sample, config)) {
      continue;
    }

    std::size_t nearest = bucket_index.findNearest(nodes, sample);
    if (nearest == std::numeric_limits<std::size_t>::max()) {
      nearest = 0;
      double nearest_dist = distance(nodes.front().point, sample);
      for (std::size_t i = 1; i < nodes.size(); ++i) {
        const double d = distance(nodes[i].point, sample);
        if (d < nearest_dist) {
          nearest_dist = d;
          nearest = i;
        }
      }
    }

    const WorldPoint candidate = steer(nodes[nearest].point, sample, config.step_size);
    if (!isSegmentFree(
        costmap,
        nodes[nearest].point,
        candidate,
        config.path_interpolation_resolution,
        config.lethal_cost_threshold,
        config.allow_unknown))
    {
      continue;
    }

    detail::SearchNode new_node{
      candidate,
      nodes[nearest].cost + distance(nodes[nearest].point, candidate),
      nearest};

    std::vector<std::size_t> neighbors =
      bucket_index.queryNeighbors(nodes, candidate, config.rewire_radius);

    if (!bucket_index.isEnabled()) {
      neighbors.clear();
      for (std::size_t i = 0; i < nodes.size(); ++i) {
        if (distance(nodes[i].point, candidate) <= config.rewire_radius) {
          neighbors.push_back(i);
        }
      }
    }

    for (const auto idx : neighbors) {
      if (!isSegmentFree(
            costmap,
            nodes[idx].point,
            candidate,
            config.path_interpolation_resolution,
            config.lethal_cost_threshold,
            config.allow_unknown))
      {
        continue;
      }

      const double candidate_cost = nodes[idx].cost + distance(nodes[idx].point, candidate);
      if (candidate_cost < new_node.cost) {
        new_node.cost = candidate_cost;
        new_node.parent = idx;
      }
    }

    nodes.push_back(new_node);
    const std::size_t new_index = nodes.size() - 1;
    bucket_index.insert(new_index, nodes[new_index].point);

    for (const auto idx : neighbors) {
      if (idx == new_node.parent) {
        continue;
      }
      if (!isSegmentFree(
            costmap,
            nodes[new_index].point,
            nodes[idx].point,
            config.path_interpolation_resolution,
            config.lethal_cost_threshold,
            config.allow_unknown))
      {
        continue;
      }

      const double rewired_cost =
        nodes[new_index].cost + distance(nodes[new_index].point, nodes[idx].point);
      if (rewired_cost < nodes[idx].cost) {
        nodes[idx].cost = rewired_cost;
        nodes[idx].parent = new_index;
        detail::propagateDescendantCosts(nodes, idx);
      }
    }

    const double distance_to_goal = distance(nodes[new_index].point, resolved_goal);
    const double goal_cost_lower_bound = goalCostLowerBound(
      nodes[new_index].cost,
      nodes[new_index].point,
      resolved_goal);

    // Once we already have a better full-path cost, skip direct goal-improvement work
    // for this node and keep the search budget for potentially better branches.
    if (goal_cost_lower_bound >= best_goal_cost) {
      continue;
    }

    if (distance_to_goal <= config.goal_tolerance &&
        isSegmentFree(
          costmap,
          nodes[new_index].point,
          resolved_goal,
          config.path_interpolation_resolution,
          config.lethal_cost_threshold,
          config.allow_unknown))
    {
      detail::recordGoalCandidate(
        new_index,
        goal_cost_lower_bound,
        best_goal_parent_index,
        best_goal_cost);
    }
  }

  if (best_goal_parent_index == std::numeric_limits<std::size_t>::max()) {
    return {};
  }

  std::vector<WorldPoint> reversed;
  reversed.push_back(resolved_goal);
  for (std::size_t idx = best_goal_parent_index;; idx = nodes[idx].parent) {
    const bool parent_is_distinct_from_goal =
      idx != best_goal_parent_index || distance(nodes[idx].point, resolved_goal) > 0.0;
    if (parent_is_distinct_from_goal) {
      reversed.push_back(nodes[idx].point);
    }
    if (idx == nodes[idx].parent) {
      break;
    }
  }

  return std::vector<WorldPoint>(reversed.rbegin(), reversed.rend());
}

}  // namespace dog_nav2_rrtstar_planner
