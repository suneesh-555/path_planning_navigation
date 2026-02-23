#include "path_planning_navigation/astar_planner.hpp"
#include <queue>
#include <chrono>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace path_planning_navigation
{

AStarPlanner::AStarPlanner(const rclcpp::NodeOptions& options) : Node("astar_planner", options)
{
  // Declare parameters
  this->declare_parameter<double>("heuristic_weight", 1.5);
  this->declare_parameter<double>("search_timeout", 2.0);
  this->declare_parameter<int>("inflation_radius", 3);
  this->declare_parameter<bool>("allow_diagonal", true);
  
  // Get parameters
  heuristic_weight_ = this->get_parameter("heuristic_weight").as_double();
  search_timeout_ = this->get_parameter("search_timeout").as_double();
  inflation_radius_ = this->get_parameter("inflation_radius").as_int();
  allow_diagonal_ = this->get_parameter("allow_diagonal").as_bool();
  
  // Create subscribers and publishers
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", 10, std::bind(&AStarPlanner::mapCallback, this, std::placeholders::_1));
    
  goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/goal_pose", 10, std::bind(&AStarPlanner::goalCallback, this, std::placeholders::_1));
    
  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/planned_path", 10);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/path_markers", 10);
  
  RCLCPP_INFO(this->get_logger(), "A* Path Planner initialized");
  RCLCPP_INFO(this->get_logger(), "Heuristic weight: %.2f", heuristic_weight_);
  RCLCPP_INFO(this->get_logger(), "Search timeout: %.2f s", search_timeout_);
  RCLCPP_INFO(this->get_logger(), "Inflation radius: %d cells", inflation_radius_);
  RCLCPP_INFO(this->get_logger(), "Allow diagonal: %s", allow_diagonal_ ? "yes" : "no");
}

AStarPlanner::~AStarPlanner()
{
  RCLCPP_INFO(this->get_logger(), "Shutting down A* Planner");
}

void AStarPlanner::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  current_map_ = msg;
  map_width_ = msg->info.width;
  map_height_ = msg->info.height;
  map_resolution_ = msg->info.resolution;
  map_origin_x_ = msg->info.origin.position.x;
  map_origin_y_ = msg->info.origin.position.y;
  
  if (!map_received_) {
    map_received_ = true;
    RCLCPP_INFO(this->get_logger(), "Map received: %d x %d, resolution: %.2f m/cell", 
                map_width_, map_height_, map_resolution_);
  }
}

void AStarPlanner::goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!map_received_) {
    RCLCPP_WARN(this->get_logger(), "Cannot plan: No map received yet");
    return;
  }
  
  RCLCPP_INFO(this->get_logger(), "Received goal: (%.2f, %.2f)", 
              msg->pose.position.x, msg->pose.position.y);
  
  // Start planning (simplified version)
  geometry_msgs::msg::Pose start;
  start.position.x = 0.0;
  start.position.y = 0.0;
  start.orientation.w = 1.0;
  
  auto start_time = std::chrono::steady_clock::now();
  
  if (planPath(start, msg->pose)) {
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
      end_time - start_time).count();
    
    RCLCPP_INFO(this->get_logger(), "Path found in %ld ms", duration);
  } else {
    RCLCPP_WARN(this->get_logger(), "No path found");
  }
}

bool AStarPlanner::planPath(
  const geometry_msgs::msg::Pose& start, 
  const geometry_msgs::msg::Pose& goal)
{
  // Convert world coordinates to grid coordinates
  int start_x = static_cast<int>((start.position.x - map_origin_x_) / map_resolution_);
  int start_y = static_cast<int>((start.position.y - map_origin_y_) / map_resolution_);
  int goal_x = static_cast<int>((goal.position.x - map_origin_x_) / map_resolution_);
  int goal_y = static_cast<int>((goal.position.y - map_origin_y_) / map_resolution_);
  
  // Check bounds
  if (start_x < 0 || start_x >= map_width_ || start_y < 0 || start_y >= map_height_ ||
      goal_x < 0 || goal_x >= map_width_ || goal_y < 0 || goal_y >= map_height_) {
    RCLCPP_ERROR(this->get_logger(), "Start or goal out of map bounds");
    return false;
  }
  
  // A* algorithm implementation (simplified)
  RCLCPP_INFO(this->get_logger(), "Planning from (%d, %d) to (%d, %d)", 
              start_x, start_y, goal_x, goal_y);
  
  // For now, publish a dummy path
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  path.header.stamp = this->now();
  
  geometry_msgs::msg::PoseStamped pose;
  pose.header = path.header;
  pose.pose = start;
  path.poses.push_back(pose);
  
  pose.pose = goal;
  path.poses.push_back(pose);
  
  path_pub_->publish(path);
  
  return true;
}

double AStarPlanner::computeHeuristic(int x1, int y1, int x2, int y2)
{
  return std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2));
}

double AStarPlanner::computeMotionCost(int x1, int y1, int x2, int y2)
{
  return std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2));
}

bool AStarPlanner::isCollisionFree(int x, int y)
{
  if (!current_map_) return false;
  if (x < 0 || x >= map_width_ || y < 0 || y >= map_height_) return false;
  
  int index = y * map_width_ + x;
  return current_map_->data[index] < 50;  // Occupancy threshold
}

bool AStarPlanner::isLineCollisionFree(int x1, int y1, int x2, int y2)
{
  // Bresenham's line algorithm for collision checking
  int dx = std::abs(x2 - x1);
  int dy = -std::abs(y2 - y1);
  int sx = x1 < x2 ? 1 : -1;
  int sy = y1 < y2 ? 1 : -1;
  int err = dx + dy;
  
  int x = x1, y = y1;
  
  while (true) {
    if (!isCollisionFree(x, y)) return false;
    
    if (x == x2 && y == y2) break;
    
    int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y += sy;
    }
  }
  
  return true;
}

}  // namespace path_planning_navigation

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(path_planning_navigation::AStarPlanner)
