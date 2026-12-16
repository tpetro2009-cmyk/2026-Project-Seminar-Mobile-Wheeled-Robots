
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection


PACKAGE = 'webots_nav2_navigation'


def generate_launch_description():
    share = get_package_share_directory(PACKAGE)

    world = os.path.join(share, 'worlds', 'home.wbt')
    robot_urdf = os.path.join(
        share, 'urdf', 'turtlebot_webots.urdf'
    )
    supervisor_urdf = os.path.join(
        share, 'urdf', 'ground_truth_supervisor.urdf'
    )
    control_config = os.path.join(
        share, 'config', 'ros2_control.yaml'
    )

    webots = WebotsLauncher(
        world=world,
        mode='realtime',
        ros2_supervisor=False,
    )

    supervisor = WebotsController(
        robot_name='ground_truth_supervisor',
        parameters=[{
            'robot_description': supervisor_urdf,
            'use_sim_time': True,
        }],
        respawn=False,
    )

    with open(robot_urdf, 'r', encoding='utf-8') as file:
        robot_description = file.read()

    robot_driver = WebotsController(
        robot_name='TurtleBot3Burger',
        parameters=[
            {
                'robot_description': robot_description,
                'use_sim_time': True,
                'set_robot_state_publisher': False,
            },
            control_config,
        ],
        remappings=[
            ('/diffdrive_controller/cmd_vel', '/cmd_vel'),
            ('/diffdrive_controller/odom', '/odom'),
        ],
        respawn=False,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )

    diff_drive = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diffdrive_controller',
            '--param-file', control_config,
            '--controller-manager-timeout', '50',
        ],
        output='screen',
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager-timeout', '50',
        ],
        output='screen',
    )

    wait_for_controllers = WaitForControllerConnection(
        target_driver=robot_driver,
        nodes_to_start=[
            diff_drive,
            joint_state_broadcaster,
        ],
    )

    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '-0.03',
            '--y', '0',
            '--z', '0.153',
            '--roll', '0',
            '--pitch', '0',
            '--yaw', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'LDS-01',
        ],
        output='screen',
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                share,
                'launch',
                'nav2_navigation.launch.py',
            )
        ),
        launch_arguments={
            'params_file': os.path.join(
                share, 'config', 'nav2_params.yaml'
            ),
            'map': os.path.join(
                share, 'maps', 'home.yaml'
            ),
            'bt_xml': os.path.join(
                share,
                'behavior_trees',
                'navigate_through_poses_w_replanning_and_recovery.xml',
            ),
        }.items(),
    )

    delayed_nav2 = TimerAction(
        period=10.0,
        actions=[nav2_launch],
    )

    return LaunchDescription([
        webots,
        supervisor,
        robot_driver,
        robot_state_publisher,
        wait_for_controllers,
        lidar_tf,
        delayed_nav2,
    ])
