#ifndef PATH_PLANNING_NAVIGATION__ASTAR_PLANNER_HPP_
#define PATH_PLANNING_NAVIGATION__ASTAR_PLANNER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <vector>
#include <queue>
#include <memory>
#include <cmath>

namespace path_planning_navigation
{

struct Node
{
  int x, y;
  double g_cost, h_cost;
  int parent_x, parent_y;
  
  Node(int x_, int y_) : x(x_), y(y_), g_cost(0), h_cost(0), parent_x(-1), parent_y(-1) {}
  
  double f_cost() const { return g_cost + h_cost; }
  
  bool operator>(const Node& other) const { return f_cost() > other.f_cost(); }
};

class AStarPlanner : public rclcpp::Node
{
public:
  explicit AStarPlanner(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~AStarPlanner();

private:
  // Callbacks
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  
  // Core planning functions
  bool planPath(const geometry_msgs::msg::Pose& start, const geometry_msgs::msg::Pose& goal);
  std::vector<geometry_msgs::msg::PoseStamped> reconstructPath(
    const Node& goal_node, 
    const std::vector<std::vector<Node>>& nodes);
  
  // Heuristics
  double computeHeuristic(int x1, int y1, int x2, int y2);
  double computeMotionCost(int x1, int y1, int x2, int y2);
  
  // Collision checking
  bool isCollisionFree(int x, int y);
  bool isLineCollisionFree(int x1, int y1, int x2, int y2);
  
  // ROS2 interfaces
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  
  // Map data
  nav_msgs::msg::OccupancyGrid::SharedPtr current_map_;
  int map_width_, map_height_;
  double map_resolution_;
  double map_origin_x_, map_origin_y_;
  
  // Parameters
  double heuristic_weight_{1.5};
  double search_timeout_{2.0};
  int inflation_radius_{3};
  bool allow_diagonal_{true};
  
  // State
  bool map_received_{false};
};

}  // namespace path_planning_navigation

#endif  // PATH_PLANNING_NAVIGATION__ASTAR_PLANNER_HPP_
