#ifndef RRG_PLANNER__RRG_PLANNER_HPP_
#define RRG_PLANNER__RRG_PLANNER_HPP_

#include <string>
#include <vector>
#include <memory>
#include <random>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace rrg_planner
{

// ---------------------------------------------------------------------------
// Data structures
// ---------------------------------------------------------------------------

struct Node
{
  double x, y;
  int id;
  std::vector<int> neighbors;
};

// ---------------------------------------------------------------------------
// Plugin class
// ---------------------------------------------------------------------------

class RRGPlanner : public nav2_core::GlobalPlanner
{
public:
  RRGPlanner() = default;
  ~RRGPlanner() = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  // ---- RRG core ----------------------------------------------------------
  Node             sampleRandom();
  int              nearestNode(double x, double y) const;
  std::vector<int> nodesWithinRadius(double x, double y, double radius) const;
  bool             isCollisionFree(double x1, double y1, double x2, double y2) const;
  bool             isPointFree(double x, double y) const;
  std::vector<int> shortestPath(int start_id, int goal_id) const;
  nav_msgs::msg::Path buildPathMsg(
    const std::vector<int> & node_ids, const std::string & frame_id) const;

  // ---- Smoothing ---------------------------------------------------------
  nav_msgs::msg::Path smoothPath(const nav_msgs::msg::Path & raw) const;

  // ---- Visualisation -----------------------------------------------------
  void publishGraphMarkers(const std::vector<int> & path_ids,
                           const std::string & frame_id);
  void clearMarkers(const std::string & frame_id);

  // ---- Costmap -----------------------------------------------------------
  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const;

  // ---- ROS members -------------------------------------------------------
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string name_;
  std::string global_frame_;

  // Visualisation publishers (lifecycle-aware)
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr
    graph_pub_;

  // ---- Parameters --------------------------------------------------------
  int     max_iterations_;
  double  step_size_;
  double  search_radius_;
  double  goal_tolerance_;
  double  path_reuse_tolerance_;
  double  map_min_x_, map_min_y_;
  double  map_max_x_, map_max_y_;
  uint8_t lethal_cost_threshold_;

  // ---- Graph state -------------------------------------------------------
  std::vector<Node> graph_;
  int next_id_{0};

  // ---- Plan cache --------------------------------------------------------
  nav_msgs::msg::Path          cached_plan_;
  geometry_msgs::msg::PoseStamped cached_goal_;
  bool has_cached_plan_{false};

  std::mt19937 rng_;
};

}  // namespace rrg_planner

#endif  // RRG_PLANNER__RRG_PLANNER_HPP_
