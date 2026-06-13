#include "rrg_planner/rrg_planner.hpp"

#include <cmath>
#include <limits>
#include <queue>
#include <algorithm>
#include <set>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(rrg_planner::RRGPlanner, nav2_core::GlobalPlanner)

namespace rrg_planner
{

// Marker IDs (stable across calls so RViz replaces rather than accumulates)
static constexpr int MARKER_GRAPH_EDGES = 0;
static constexpr int MARKER_GRAPH_NODES = 1;
static constexpr int MARKER_PATH_LINE   = 2;
static constexpr int MARKER_PATH_NODES  = 3;
static constexpr int MARKER_START       = 4;
static constexpr int MARKER_GOAL        = 5;

// =============================================================================
// Lifecycle
// =============================================================================

void RRGPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_         = parent;
  name_         = name;
  tf_           = tf;
  costmap_ros_  = costmap_ros;
  costmap_      = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();

  auto node = node_.lock();

  // ---- Parameters --------------------------------------------------------
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".max_iterations",        rclcpp::ParameterValue(1500));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".step_size",             rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".search_radius",         rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".goal_tolerance",        rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".path_reuse_tolerance",  rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".lethal_cost_threshold", rclcpp::ParameterValue(252));

  node->get_parameter(name_ + ".max_iterations",        max_iterations_);
  node->get_parameter(name_ + ".step_size",             step_size_);
  node->get_parameter(name_ + ".search_radius",         search_radius_);
  node->get_parameter(name_ + ".goal_tolerance",        goal_tolerance_);
  node->get_parameter(name_ + ".path_reuse_tolerance",  path_reuse_tolerance_);
  int lethal;
  node->get_parameter(name_ + ".lethal_cost_threshold", lethal);
  lethal_cost_threshold_ = static_cast<uint8_t>(lethal);

  // ---- Visualisation publisher -------------------------------------------
  graph_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
    "rrg_graph", rclcpp::QoS(1).transient_local());

  rng_.seed(42);

  RCLCPP_INFO(node->get_logger(),
    "RRGPlanner configured. Publishing graph on ~/rrg_graph");
}

void RRGPlanner::cleanup()
{
  RCLCPP_INFO(node_.lock()->get_logger(), "RRGPlanner cleaning up");
  graph_.clear();
  next_id_ = 0;
  has_cached_plan_ = false;
  graph_pub_.reset();
}

void RRGPlanner::activate()
{
  RCLCPP_INFO(node_.lock()->get_logger(), "RRGPlanner activating");
  graph_pub_->on_activate();
}

void RRGPlanner::deactivate()
{
  RCLCPP_INFO(node_.lock()->get_logger(), "RRGPlanner deactivating");
  graph_pub_->on_deactivate();
  has_cached_plan_ = false;
}

// =============================================================================
// createPlan
// =============================================================================

nav_msgs::msg::Path RRGPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  auto node = node_.lock();

  // ---- Return cached plan if goal hasn't moved ---------------------------
  if (has_cached_plan_) {
    double dg = std::hypot(
      goal.pose.position.x - cached_goal_.pose.position.x,
      goal.pose.position.y - cached_goal_.pose.position.y);
    if (dg < path_reuse_tolerance_) {
      RCLCPP_DEBUG(node->get_logger(), "RRGPlanner: reusing cached plan and pruning");
      
      // Find the closest pose in cached_plan_ to the current start pose
      double min_dist = std::numeric_limits<double>::max();
      std::size_t closest_idx = 0;
      for (std::size_t i = 0; i < cached_plan_.poses.size(); ++i) {
        double dist = std::hypot(
          start.pose.position.x - cached_plan_.poses[i].pose.position.x,
          start.pose.position.y - cached_plan_.poses[i].pose.position.y);
        if (dist < min_dist) {
          min_dist = dist;
          closest_idx = i;
        }
      }

      // Construct a pruned plan starting at the current start pose
      nav_msgs::msg::Path pruned_plan;
      pruned_plan.header = cached_plan_.header;
      pruned_plan.header.stamp = node->now();
      
      // First pose is the current start pose
      pruned_plan.poses.push_back(start);
      
      // Append the remaining poses from the closest index to the end
      for (std::size_t i = closest_idx; i < cached_plan_.poses.size(); ++i) {
        double dist_to_start = std::hypot(
          start.pose.position.x - cached_plan_.poses[i].pose.position.x,
          start.pose.position.y - cached_plan_.poses[i].pose.position.y);
        // Only append if it is not duplicate of start or if it is the goal
        if (dist_to_start > 0.05 || i == cached_plan_.poses.size() - 1) {
          pruned_plan.poses.push_back(cached_plan_.poses[i]);
        }
      }
      return pruned_plan;
    }
  }

  RCLCPP_INFO(node->get_logger(),
    "RRGPlanner: planning (%.2f,%.2f) → (%.2f,%.2f)",
    start.pose.position.x, start.pose.position.y,
    goal.pose.position.x,  goal.pose.position.y);

  // ---- Map bounds --------------------------------------------------------
  map_min_x_ = costmap_->getOriginX();
  map_min_y_ = costmap_->getOriginY();
  map_max_x_ = map_min_x_ + costmap_->getSizeInMetersX();
  map_max_y_ = map_min_y_ + costmap_->getSizeInMetersY();

  // ---- Reset graph -------------------------------------------------------
  graph_.clear();
  next_id_ = 0;

  std::size_t seed =
    std::hash<double>{}(goal.pose.position.x) ^
   (std::hash<double>{}(goal.pose.position.y) << 1);
  rng_.seed(static_cast<uint32_t>(seed));

  Node start_node;
  start_node.x  = start.pose.position.x;
  start_node.y  = start.pose.position.y;
  start_node.id = next_id_++;
  graph_.push_back(start_node);

  const double gx = goal.pose.position.x;
  const double gy = goal.pose.position.y;
  int goal_node_id = -1;

  // Fast path: if start→goal is collision-free, return direct path immediately
  if (isCollisionFree(start_node.x, start_node.y, gx, gy)) {
    RCLCPP_INFO(node->get_logger(), "RRGPlanner: direct path to goal, skipping graph");
    Node goal_node; goal_node.x = gx; goal_node.y = gy; goal_node.id = next_id_++;
    graph_.push_back(goal_node);
    std::vector<int> direct_ids = {0, goal_node.id};
    nav_msgs::msg::Path plan = buildPathMsg(direct_ids, global_frame_);
    plan.header.stamp = node->now();
    publishGraphMarkers(direct_ids, global_frame_);
    cached_plan_ = plan; cached_goal_ = goal; has_cached_plan_ = true;
    return plan;
  }

  std::uniform_real_distribution<double> bias_dist(0.0, 1.0);

  // ---- RRG main loop -----------------------------------------------------
  for (int iter = 0; iter < max_iterations_; ++iter)
  {
    Node rand_node = sampleRandom();
    if (bias_dist(rng_) < 0.35) { rand_node.x = gx; rand_node.y = gy; }

    int    nearest_id = nearestNode(rand_node.x, rand_node.y);
    Node & nearest    = graph_[nearest_id];

    double dx = rand_node.x - nearest.x;
    double dy = rand_node.y - nearest.y;
    double d  = std::hypot(dx, dy);
    if (d < 1e-6) continue;

    double new_x = nearest.x + (dx / d) * std::min(step_size_, d);
    double new_y = nearest.y + (dy / d) * std::min(step_size_, d);

    if (!isPointFree(new_x, new_y)) continue;
    if (!isCollisionFree(nearest.x, nearest.y, new_x, new_y)) continue;

    Node new_node;
    new_node.x  = new_x;
    new_node.y  = new_y;
    new_node.id = next_id_++;
    graph_.push_back(new_node);
    int new_id = new_node.id;

    auto already = [&](int a, int b) {
      auto & v = graph_[a].neighbors;
      return std::find(v.begin(), v.end(), b) != v.end();
    };

    for (int nid : nodesWithinRadius(new_x, new_y, search_radius_)) {
      if (nid == new_id) continue;
      Node & nb = graph_[nid];
      if (isCollisionFree(new_x, new_y, nb.x, nb.y) && !already(new_id, nid)) {
        graph_[new_id].neighbors.push_back(nid);
        nb.neighbors.push_back(new_id);
      }
    }
    if (!already(new_id, nearest_id)) {
      graph_[new_id].neighbors.push_back(nearest_id);
      graph_[nearest_id].neighbors.push_back(new_id);
    }

    if (std::hypot(new_x - gx, new_y - gy) < goal_tolerance_) {
      Node goal_node;
      goal_node.x  = gx;
      goal_node.y  = gy;
      goal_node.id = next_id_++;
      graph_.push_back(goal_node);
      goal_node_id = goal_node.id;
      graph_[new_id].neighbors.push_back(goal_node_id);
      graph_[goal_node_id].neighbors.push_back(new_id);
      break;
    }
  }

  if (goal_node_id == -1) {
    RCLCPP_WARN(node->get_logger(),
      "RRGPlanner: goal not reached in %d iterations", max_iterations_);
    clearMarkers(global_frame_);
    has_cached_plan_ = false;
    return nav_msgs::msg::Path{};
  }

  // ---- Shortest path -----------------------------------------------------
  std::vector<int> path_ids = shortestPath(0, goal_node_id);
  if (path_ids.empty()) {
    RCLCPP_WARN(node->get_logger(), "RRGPlanner: Dijkstra found no path");
    has_cached_plan_ = false;
    return nav_msgs::msg::Path{};
  }

  // ---- Build & smooth path -----------------------------------------------
  nav_msgs::msg::Path raw  = buildPathMsg(path_ids, global_frame_);
  nav_msgs::msg::Path plan = smoothPath(raw);
  plan.header.stamp = node->now();

  RCLCPP_INFO(node->get_logger(),
    "RRGPlanner: %zu waypoints (smoothed from %zu), graph has %zu nodes",
    plan.poses.size(), raw.poses.size(), graph_.size());

  // ---- Publish visualisation markers -------------------------------------
  publishGraphMarkers(path_ids, global_frame_);

  // ---- Cache & return ----------------------------------------------------
  cached_plan_     = plan;
  cached_goal_     = goal;
  has_cached_plan_ = true;
  return plan;
}

// =============================================================================
// Visualisation
// =============================================================================

void RRGPlanner::publishGraphMarkers(
  const std::vector<int> & path_ids,
  const std::string & frame_id)
{
  if (!graph_pub_ || !graph_pub_->is_activated()) return;

  auto now = node_.lock()->now();
  visualization_msgs::msg::MarkerArray ma;

  // Build a set of path node ids for fast lookup
  std::set<int> path_set(path_ids.begin(), path_ids.end());

  // ------------------------------------------------------------------
  // 1. Graph edges  (thin grey lines)
  // ------------------------------------------------------------------
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp    = now;
    m.ns              = "rrg_edges";
    m.id              = MARKER_GRAPH_EDGES;
    m.type            = visualization_msgs::msg::Marker::LINE_LIST;
    m.action          = visualization_msgs::msg::Marker::ADD;
    m.scale.x         = 0.01;   // line width [m]
    m.color.r = 0.5f; m.color.g = 0.5f; m.color.b = 0.5f; m.color.a = 0.4f;
    m.pose.orientation.w = 1.0;

    for (const auto & n : graph_) {
      for (int nb_id : n.neighbors) {
        if (nb_id > n.id) {          // avoid duplicate lines
          geometry_msgs::msg::Point p1, p2;
          p1.x = n.x;               p1.y = n.y;
          p2.x = graph_[nb_id].x;   p2.y = graph_[nb_id].y;
          m.points.push_back(p1);
          m.points.push_back(p2);
        }
      }
    }
    ma.markers.push_back(m);
  }

  // ------------------------------------------------------------------
  // 2. Graph nodes  (small cyan spheres)
  // ------------------------------------------------------------------
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp    = now;
    m.ns              = "rrg_nodes";
    m.id              = MARKER_GRAPH_NODES;
    m.type            = visualization_msgs::msg::Marker::SPHERE_LIST;
    m.action          = visualization_msgs::msg::Marker::ADD;
    m.scale.x = m.scale.y = m.scale.z = 0.04;
    m.color.r = 0.0f; m.color.g = 0.8f; m.color.b = 0.8f; m.color.a = 0.5f;
    m.pose.orientation.w = 1.0;

    for (const auto & n : graph_) {
      geometry_msgs::msg::Point p;
      p.x = n.x; p.y = n.y;
      m.points.push_back(p);
    }
    ma.markers.push_back(m);
  }

  // ------------------------------------------------------------------
  // 3. Shortest path line  (thick green line)
  // ------------------------------------------------------------------
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp    = now;
    m.ns              = "rrg_path_line";
    m.id              = MARKER_PATH_LINE;
    m.type            = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action          = visualization_msgs::msg::Marker::ADD;
    m.scale.x         = 0.05;
    m.color.r = 0.0f; m.color.g = 1.0f; m.color.b = 0.2f; m.color.a = 0.9f;
    m.pose.orientation.w = 1.0;

    for (int id : path_ids) {
      geometry_msgs::msg::Point p;
      p.x = graph_[id].x; p.y = graph_[id].y;
      m.points.push_back(p);
    }
    ma.markers.push_back(m);
  }

  // ------------------------------------------------------------------
  // 4. Path waypoint spheres  (slightly larger, bright green)
  // ------------------------------------------------------------------
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp    = now;
    m.ns              = "rrg_path_nodes";
    m.id              = MARKER_PATH_NODES;
    m.type            = visualization_msgs::msg::Marker::SPHERE_LIST;
    m.action          = visualization_msgs::msg::Marker::ADD;
    m.scale.x = m.scale.y = m.scale.z = 0.08;
    m.color.r = 0.1f; m.color.g = 1.0f; m.color.b = 0.1f; m.color.a = 1.0f;
    m.pose.orientation.w = 1.0;

    for (int id : path_ids) {
      geometry_msgs::msg::Point p;
      p.x = graph_[id].x; p.y = graph_[id].y;
      m.points.push_back(p);
    }
    ma.markers.push_back(m);
  }

  // ------------------------------------------------------------------
  // 5. Start marker  (blue sphere, larger)
  // ------------------------------------------------------------------
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp    = now;
    m.ns              = "rrg_start";
    m.id              = MARKER_START;
    m.type            = visualization_msgs::msg::Marker::SPHERE;
    m.action          = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = graph_[0].x;
    m.pose.position.y = graph_[0].y;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 0.15;
    m.color.r = 0.0f; m.color.g = 0.4f; m.color.b = 1.0f; m.color.a = 1.0f;
    ma.markers.push_back(m);
  }

  // ------------------------------------------------------------------
  // 6. Goal marker  (red sphere, larger)
  // ------------------------------------------------------------------
  {
    const Node & goal_node = graph_.back();
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp    = now;
    m.ns              = "rrg_goal";
    m.id              = MARKER_GOAL;
    m.type            = visualization_msgs::msg::Marker::SPHERE;
    m.action          = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = goal_node.x;
    m.pose.position.y = goal_node.y;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 0.15;
    m.color.r = 1.0f; m.color.g = 0.2f; m.color.b = 0.0f; m.color.a = 1.0f;
    ma.markers.push_back(m);
  }

  graph_pub_->publish(ma);
}

void RRGPlanner::clearMarkers(const std::string & frame_id)
{
  if (!graph_pub_ || !graph_pub_->is_activated()) return;

  visualization_msgs::msg::MarkerArray ma;
  auto now = node_.lock()->now();

  for (int id : {MARKER_GRAPH_EDGES, MARKER_GRAPH_NODES,
                 MARKER_PATH_LINE, MARKER_PATH_NODES,
                 MARKER_START, MARKER_GOAL})
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp    = now;
    m.id              = id;
    m.action          = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(m);
  }
  graph_pub_->publish(ma);
}

// =============================================================================
// Path smoothing – greedy shortcutting
// =============================================================================

nav_msgs::msg::Path RRGPlanner::smoothPath(const nav_msgs::msg::Path & raw) const
{
  if (raw.poses.size() < 3) return raw;

  // Step 1: DISABLE greedy shortcutting, just copy the raw path nodes exactly
  std::vector<geometry_msgs::msg::PoseStamped> waypoints;
  for (const auto & p : raw.poses) {
    waypoints.push_back(p);
  }

  // Step 2: KEEP densification — insert interpolated poses so no gap exceeds 0.15 m
  // (This ensures the local controller doesn't fail due to large gaps between RRG nodes)
  const double max_gap = 0.15;
  nav_msgs::msg::Path smooth;
  smooth.header = raw.header;

  for (std::size_t w = 0; w + 1 < waypoints.size(); ++w) {
    double x1 = waypoints[w].pose.position.x;
    double y1 = waypoints[w].pose.position.y;
    double x2 = waypoints[w+1].pose.position.x;
    double y2 = waypoints[w+1].pose.position.y;
    double dist = std::hypot(x2 - x1, y2 - y1);
    double yaw  = std::atan2(y2 - y1, x2 - x1);

    int steps = std::max(1, static_cast<int>(std::ceil(dist / max_gap)));
    for (int s = 0; s < steps; ++s) {
      double t = static_cast<double>(s) / steps;
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id       = raw.header.frame_id;
      ps.pose.position.x       = x1 + t * (x2 - x1);
      ps.pose.position.y       = y1 + t * (y2 - y1);
      ps.pose.position.z       = 0.0;
      ps.pose.orientation.z    = std::sin(yaw * 0.5);
      ps.pose.orientation.w    = std::cos(yaw * 0.5);
      smooth.poses.push_back(ps);
    }
  }
  // Add final pose
  smooth.poses.push_back(waypoints.back());
  return smooth;
}

// =============================================================================
// RRG helpers
// =============================================================================

Node RRGPlanner::sampleRandom()
{
  std::uniform_real_distribution<double> dx(map_min_x_, map_max_x_);
  std::uniform_real_distribution<double> dy(map_min_y_, map_max_y_);
  Node n; n.x = dx(rng_); n.y = dy(rng_); n.id = -1;
  return n;
}

int RRGPlanner::nearestNode(double x, double y) const
{
  int best = 0; double best_d = std::numeric_limits<double>::max();
  for (const auto & n : graph_) {
    double d = std::hypot(n.x - x, n.y - y);
    if (d < best_d) { best_d = d; best = n.id; }
  }
  return best;
}

std::vector<int> RRGPlanner::nodesWithinRadius(double x, double y, double r) const
{
  std::vector<int> res; double r2 = r * r;
  for (const auto & n : graph_) {
    double dx = n.x - x, dy = n.y - y;
    if (dx*dx + dy*dy <= r2) res.push_back(n.id);
  }
  return res;
}

bool RRGPlanner::isPointFree(double x, double y) const
{
  unsigned int mx, my;
  if (!costmap_->worldToMap(x, y, mx, my)) return false;
  return costmap_->getCost(mx, my) < lethal_cost_threshold_;
}

bool RRGPlanner::isCollisionFree(double x1, double y1, double x2, double y2) const
{
  double res = costmap_->getResolution();
  int steps  = static_cast<int>(std::hypot(x2-x1, y2-y1) / (res * 0.5)) + 1;
  for (int i = 1; i <= steps; ++i) {
    double t = static_cast<double>(i) / steps;
    if (!isPointFree(x1 + t*(x2-x1), y1 + t*(y2-y1))) return false;
  }
  return true;
}

bool RRGPlanner::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  return costmap_->worldToMap(wx, wy, mx, my);
}

// =============================================================================
// Dijkstra
// =============================================================================

std::vector<int> RRGPlanner::shortestPath(int start_id, int goal_id) const
{
  int n = static_cast<int>(graph_.size());
  std::vector<double> dist(n, std::numeric_limits<double>::infinity());
  std::vector<int>    prev(n, -1);
  dist[start_id] = 0.0;

  using pdi = std::pair<double,int>;
  std::priority_queue<pdi, std::vector<pdi>, std::greater<pdi>> pq;
  pq.push({0.0, start_id});

  while (!pq.empty()) {
    auto [d, u] = pq.top(); pq.pop();
    if (d > dist[u]) continue;
    if (u == goal_id) break;
    for (int v : graph_[u].neighbors) {
      double nd = dist[u] + std::hypot(graph_[u].x-graph_[v].x, graph_[u].y-graph_[v].y);
      if (nd < dist[v]) { dist[v]=nd; prev[v]=u; pq.push({nd,v}); }
    }
  }

  if (std::isinf(dist[goal_id])) return {};
  std::vector<int> path;
  for (int c = goal_id; c != -1; c = prev[c]) path.push_back(c);
  std::reverse(path.begin(), path.end());
  return path;
}

// =============================================================================
// Build nav_msgs::Path
// =============================================================================

nav_msgs::msg::Path RRGPlanner::buildPathMsg(
  const std::vector<int> & ids, const std::string & frame) const
{
  nav_msgs::msg::Path p;
  p.header.frame_id = frame;

  for (std::size_t i = 0; i < ids.size(); ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = frame;
    ps.pose.position.x = graph_[ids[i]].x;
    ps.pose.position.y = graph_[ids[i]].y;
    ps.pose.position.z = 0.0;

    // Compute yaw pointing toward the next node
    double yaw = 0.0;
    if (i + 1 < ids.size()) {
      double dx = graph_[ids[i+1]].x - graph_[ids[i]].x;
      double dy = graph_[ids[i+1]].y - graph_[ids[i]].y;
      yaw = std::atan2(dy, dx);
    } else if (i > 0) {
      double dx = graph_[ids[i]].x - graph_[ids[i-1]].x;
      double dy = graph_[ids[i]].y - graph_[ids[i-1]].y;
      yaw = std::atan2(dy, dx);
    }

    // yaw -> quaternion (Z rotation only)
    ps.pose.orientation.x = 0.0;
    ps.pose.orientation.y = 0.0;
    ps.pose.orientation.z = std::sin(yaw * 0.5);
    ps.pose.orientation.w = std::cos(yaw * 0.5);

    p.poses.push_back(ps);
  }
  return p;
}

}  // namespace rrg_planner
