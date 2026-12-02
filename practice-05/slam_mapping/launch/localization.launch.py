
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression

from launch_ros.actions import Node

from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection


PACKAGE = 'webots_amcl_localization'


def generate_launch_description():
    share = get_package_share_directory(PACKAGE)
    encoder_noise = LaunchConfiguration('encoder_noise')
    world_name = PythonExpression([
        "'home_noise_0.wbt' if '",
        encoder_noise,
        "' == '0.0' else 'home_noise_002.wbt' if '",
        encoder_noise,
        "' == '0.02' else 'home_noise_01.wbt'"
    ])
    world = PathJoinSubstitution([
        share,
        'worlds',
        world_name
    ])
    robot_urdf = os.path.join(share, 'urdf', 'turtlebot_webots.urdf')
    supervisor_urdf = os.path.join(
        share, 'urdf', 'ground_truth_supervisor.urdf'
    )
    control_config = os.path.join(share, 'config', 'ros2_control.yaml')
    slam_config_name = LaunchConfiguration('slam_config_name')
    slam_config = PathJoinSubstitution([
        share,
        'config',
        slam_config_name
    ])
    encoder_noise = LaunchConfiguration('encoder_noise')
    linear_speed = LaunchConfiguration('linear_speed')
    angular_speed = LaunchConfiguration('angular_speed')
    laps = LaunchConfiguration('laps')
    bag_name = LaunchConfiguration('bag_name')
    bag_dir = os.path.join(share, 'bags')
    bag_path = PathJoinSubstitution([bag_dir, bag_name])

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
        respawn=True,
    )

    with open(robot_urdf, 'r', encoding='utf-8') as f:
        robot_description = f.read()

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
        respawn=True,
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

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_config,
            {'use_sim_time': True},
        ],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['slam_toolbox'],
        }],
    )

    trajectory_publisher = Node(
        package='webots_amcl_localization',
        executable='trajectory_publisher',
        name='trajectory_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'linear_speed': linear_speed,
            'angular_speed': angular_speed,
            'laps': laps,
        }],
    )

    bag_record = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '-o', bag_path,
            '--use-sim-time',
            '/scan',
            '/odom',
            '/tf',
            '/tf_static',
            '/map',
            '/clock',
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'encoder_noise',
            default_value='0.0',
            description='Wheel encoder noise: 0.0, 0.02 or 0.1'
        ),
        DeclareLaunchArgument(
            'linear_speed',
            default_value='0.12',
        ),
        DeclareLaunchArgument(
            'angular_speed',
            default_value='0.08',
        ),
        DeclareLaunchArgument(
            'laps',
            default_value='4',
        ),
        DeclareLaunchArgument(
            'bag_name',
            default_value='experiment_1',
        ),
        DeclareLaunchArgument(
            'slam_config_name',
            default_value='slam.yaml',
            description='SLAM configuration file'
        ),
        webots,
        supervisor,
        robot_driver,
        robot_state_publisher,
        wait_for_controllers,
        lidar_tf,
        slam,
        lifecycle_manager,
        bag_record,
        trajectory_publisher,
    ])
