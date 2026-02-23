cmake_minimum_required(VERSION 3.8)
project(path_planning_navigation)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

# A* Planner library
add_library(astar_planner SHARED src/planners/astar_planner.cpp)
target_include_directories(astar_planner PUBLIC include)
ament_target_dependencies(astar_planner
  rclcpp
  rclcpp_components
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
)

# Executable wrapper
add_executable(astar_planner_node src/planners/astar_planner_node.cpp)
target_link_libraries(astar_planner_node astar_planner)
ament_target_dependencies(astar_planner_node rclcpp)

# Install
install(TARGETS
  astar_planner
  astar_planner_node
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  worlds
  maps
  params
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  include/
  DESTINATION include/${PROJECT_NAME}
)

ament_package()
