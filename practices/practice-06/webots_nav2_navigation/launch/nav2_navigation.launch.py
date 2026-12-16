import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch.actions import TimerAction


def generate_launch_description():
    package_dir = get_package_share_directory(
        'webots_nav2_navigation'
    )

    default_params = os.path.join(
        package_dir, 'config', 'nav2_params.yaml'
    )

    default_map = os.path.join(
        package_dir, 'maps', 'home.yaml'
    )

    default_bt = os.path.join(
        package_dir,
        'behavior_trees',
        'navigate_through_poses_w_replanning_and_recovery.xml'
    )

    params_file = LaunchConfiguration('params_file')
    map_file = LaunchConfiguration('map')
    bt_file = LaunchConfiguration('bt_xml')

    common_params = [params_file]

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=common_params + [{
            'yaml_filename': map_file,
            'use_sim_time': True
        }]
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=common_params
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=common_params
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=common_params + [{
            'enable_stamped_cmd_vel': True
        }]
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=common_params + [{
            'enable_stamped_cmd_vel': True
        }]
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=common_params + [{
            'default_nav_through_poses_bt_xml': bt_file,
            'use_sim_time': True
        }]
    )

    lifecycle_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server', 'amcl']
        }]
    )

    lifecycle_navigation = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': [
                'planner_server',
                'controller_server',
                'behavior_server',
                'bt_navigator'
            ]
        }]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params
        ),
        DeclareLaunchArgument(
            'map',
            default_value=default_map
        ),
        DeclareLaunchArgument(
            'bt_xml',
            default_value=default_bt
        ),

        map_server,
        amcl,
        planner_server,
        controller_server,
        behavior_server,
        bt_navigator,
        lifecycle_localization,

        TimerAction(
            period=5.0,
            actions=[lifecycle_navigation]
        )
    ])
