from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Only start AMCL — map is already being published by gym bridge
    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'global_frame_id': 'map',
            'scan_topic': '/scan',
            'min_particles': 500,
            'max_particles': 2000,
            'update_min_d': 0.25,
            'update_min_a': 0.2,
            'resample_interval': 1,
            'transform_tolerance': 1.0,
        }]
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['amcl']
        }]
    )

    return LaunchDescription([
        amcl_node,
        lifecycle_manager
    ])

