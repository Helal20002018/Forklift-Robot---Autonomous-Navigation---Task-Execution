from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get package directory
    pkg_behavior_tree = get_package_share_directory('behavior_tree_bot')
    
    # Path to config file
    config_file = os.path.join(pkg_behavior_tree, 'config', 'waypoints.yaml')
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    declare_config_path = DeclareLaunchArgument(
        'config_path',
        default_value=config_file,
        description='Path to waypoints configuration file'
    )
    
    # Behavior Tree Node
    behavior_tree_node = Node(
        package='behavior_tree_bot',
        executable='behavior_tree_node.py',
        name='behavior_tree_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'config_path': config_path}
        ],
        remappings=[
            ('/navigate_to_pose', '/navigate_to_pose')
        ]
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        declare_config_path,
        behavior_tree_node
    ])