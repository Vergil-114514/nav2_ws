#include "dog_nav2_rrtstar_planner/rrtstar_planner.hpp"

#include <cstdint>
#include <utility>

#include "dog_nav2_rrtstar_planner/costmap_utils.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

#if __has_include("nav2_core/planner_exceptions.hpp")
#include "nav2_core/planner_exceptions.hpp"
#elif __has_include("nav2_core/exceptions.hpp")
#include "nav2_core/exceptions.hpp"
#else
#error "No compatible nav2_core planner exception header found."
#endif

namespace dog_nav2_rrtstar_planner
{

void RRTStarPlanner::declareParameters()
{
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".step_size", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".goal_sample_rate", rclcpp::ParameterValue(0.15));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".max_iterations", rclcpp::ParameterValue(2000));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".max_planning_time", rclcpp::ParameterValue(0.2));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".rewire_radius", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".tolerance", rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".allow_unknown", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".lethal_cost_threshold", rclcpp::ParameterValue(253));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".path_interpolation_resolution", rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".random_seed", rclcpp::ParameterValue(1));
}

void RRTStarPlanner::loadParameters()
{
  node_->get_parameter(plugin_name_ + ".step_size", config_.step_size);
  node_->get_parameter(plugin_name_ + ".goal_sample_rate", config_.goal_sample_rate);
  node_->get_parameter(plugin_name_ + ".max_iterations", config_.max_iterations);
  node_->get_parameter(plugin_name_ + ".max_planning_time", config_.max_planning_time);
  node_->get_parameter(plugin_name_ + ".rewire_radius", config_.rewire_radius);
  node_->get_parameter(plugin_name_ + ".tolerance", config_.goal_tolerance);
  node_->get_parameter(plugin_name_ + ".allow_unknown", config_.allow_unknown);
  node_->get_parameter(
    plugin_name_ + ".path_interpolation_resolution",
    config_.path_interpolation_resolution);

  int lethal_cost_threshold = 253;
  int random_seed = 1;
  node_->get_parameter(plugin_name_ + ".lethal_cost_threshold", lethal_cost_threshold);
  node_->get_parameter(plugin_name_ + ".random_seed", random_seed);
  config_.lethal_cost_threshold = static_cast<unsigned char>(lethal_cost_threshold);
  config_.random_seed = static_cast<std::uint32_t>(random_seed);
}

void RRTStarPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {
    throw nav2_core::PlannerException(
            "RRTStarPlanner failed to lock the parent lifecycle node.");
  }
  if (!costmap_ros) {
    throw nav2_core::PlannerException(
            "RRTStarPlanner received a null Costmap2DROS instance.");
  }

  plugin_name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  costmap_ = costmap_ros_->getCostmap();
  if (!costmap_) {
    throw nav2_core::PlannerException(
            "RRTStarPlanner could not access the underlying costmap.");
  }
  global_frame_ = costmap_ros_->getGlobalFrameID();

  declareParameters();
  loadParameters();
}

void RRTStarPlanner::cleanup()
{
  costmap_ = nullptr;
  costmap_ros_.reset();
  tf_.reset();
  node_.reset();
}

void RRTStarPlanner::activate()
{
}

void RRTStarPlanner::deactivate()
{
}

nav_msgs::msg::Path RRTStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  if (!costmap_ || !node_) {
    throw nav2_core::PlannerException("RRTStarPlanner is not configured.");
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();

  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_) {
    throw nav2_core::PlannerException(
            "RRTStarPlanner received poses outside the global frame.");
  }

  const auto world_path = solveRRTStar(
    *costmap_,
    WorldPoint{start.pose.position.x, start.pose.position.y},
    WorldPoint{goal.pose.position.x, goal.pose.position.y},
    config_);

  if (world_path.empty()) {
    throw nav2_core::PlannerException("RRTStarPlanner failed to find a valid path.");
  }

  for (const auto & point : world_path) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = point.x;
    pose.pose.position.y = point.y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation = goal.pose.orientation;
    path.poses.push_back(pose);
  }

  path.poses = simplifyPath(
    *costmap_,
    path.poses,
    config_.path_interpolation_resolution,
    config_.lethal_cost_threshold,
    config_.allow_unknown);

  if (!path.poses.empty()) {
    path.poses.front().header = path.header;
    path.poses.front().pose = start.pose;
    path.poses.back().header = path.header;
    path.poses.back().pose.orientation = goal.pose.orientation;
  }

  return path;
}

}  // namespace dog_nav2_rrtstar_planner

PLUGINLIB_EXPORT_CLASS(
  dog_nav2_rrtstar_planner::RRTStarPlanner,
  nav2_core::GlobalPlanner)
