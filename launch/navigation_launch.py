from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    TimerAction
)
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
import os

def wait_for_topics(context, *args, **kwargs):
    """Helper: Wait for essential topics before launching Nav2 nodes."""
    import rclpy
    from rclpy.node import Node as RclNode
    import time

    rclpy.init(args=None)
    node = RclNode("topic_waiter")
    required_topics = ["/ego_racecar/odom", "/scan"]
    found = {t: False for t in required_topics}

    print("\n[nav2_launch] Waiting for required topics: /ego_racecar/odom and /scan ...")
    start_time = time.time()
    while not all(found.values()):
        topics = [t[0] for t in node.get_topic_names_and_types()]
        for t in required_topics:
            if t in topics:
                found[t] = True
        if time.time() - start_time > 30:
            print("[nav2_launch] Timeout waiting for topics — continuing anyway.")
            break
        time.sleep(1)

    node.destroy_node()
    rclpy.shutdown()
    print("[nav2_launch] Required topics detected, starting Nav2...")
    return []


def generate_launch_description():

    pkg_f1tenth_gym_ros = FindPackageShare(package='f1tenth_gym_ros').find('f1tenth_gym_ros')
    map_file = '/sim_ws/src/f1tenth_gym_ros/maps/levine.yaml'
    params_file = '/sim_ws/src/f1tenth_gym_ros/config/nav2_params.yaml'

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=map_file,
        description='Full path to map file to load')
    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=params_file,
        description='Full path to the ROS2 parameters file to use')






    # --- Nav2 Core Nodes ---
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': LaunchConfiguration('map')
        }]
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[LaunchConfiguration('params_file')],
        remappings=[('/scan', '/scan')]
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[LaunchConfiguration('params_file')]
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[LaunchConfiguration('params_file')]
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[LaunchConfiguration('params_file')]
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': [
                'map_server',
                'planner_server',
                'controller_server',
                'bt_navigator'
            ]
        }]
    )

    # --- Launch Sequence ---
    delayed_nav2_nodes = TimerAction(
        period=2.0,
        actions=[
            map_server,
            planner_server,
            controller_server,
            bt_navigator,
            lifecycle_manager
        ]
    )

    return LaunchDescription([
        declare_map_yaml_cmd,
        declare_params_file_cmd,
        OpaqueFunction(function=wait_for_topics),

        
        delayed_nav2_nodes
    ])

