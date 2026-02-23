#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('path_planning_navigation')
    
    # Start Gazebo with obstacle course
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        )
    )
    
    # Spawn robot
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'robot', '-file', os.path.join(pkg_dir, 'worlds', 'obstacle_course.world')],
        output='screen'
    )
    
    # A* Planner node
    astar_planner = Node(
        package='path_planning_navigation',
        executable='astar_planner',
        name='astar_planner',
        parameters=[os.path.join(pkg_dir, 'config', 'astar_params.yaml')],
        output='screen'
    )
    
    # RViz for visualization
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_dir, 'config', 'rviz', 'planning.rviz')]
    )
    
    return LaunchDescription([
        gazebo,
        spawn_robot,
        astar_planner,
        rviz
    ])
