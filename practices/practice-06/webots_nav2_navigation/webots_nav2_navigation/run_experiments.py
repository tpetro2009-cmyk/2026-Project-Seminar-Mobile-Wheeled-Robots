import csv
import json
import math
import os
import signal
import subprocess
import time

import rclpy

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from lifecycle_msgs.srv import GetState

from webots_nav2_navigation.experiment_recorder import (
    ExperimentRecorder
)


PACKAGE = 'webots_nav2_navigation'

RUNS = 5
NAVIGATION_TIMEOUT = 180.0
STARTUP_TIMEOUT = 120.0
WAYPOINT_RADIUS = 0.25

# Fixed route in Webots map coordinates.
WAYPOINTS = [
    (1.5, 1.8),
    (0.8, 2.0),
    (-1.2, 1.8),
    (-1.5, -0.8),
]

# Desired orientation at each waypoint.
YAW_ANGLES = [
    math.pi / 2.0,
    2.863,
    -3.042,
    -1.686,
]


def make_pose(node, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg()

    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0

    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)

    return pose


def stop_process(process):
    if process is None or process.poll() is not None:
        return

    try:
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def spin_nodes(node, recorder, timeout=0.05):
    executor = getattr(node, '_experiment_executor', None)

    if executor is None:
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        node._experiment_executor = executor
        node._experiment_recorder = None

    current_recorder = node._experiment_recorder

    if current_recorder is not recorder:
        if current_recorder is not None:
            executor.remove_node(current_recorder)

        executor.add_node(recorder)
        node._experiment_recorder = recorder

    executor.spin_once(timeout_sec=timeout)


def wait_for_clock_and_tf(node, recorder, timeout):
    deadline = time.monotonic() + timeout
    diagnostic_printed = False

    node.get_logger().info('Ожидаем /clock и Ground Truth TF')

    while time.monotonic() < deadline:
        spin_nodes(node, recorder, timeout=0.1)

        clock = node.get_clock().now().nanoseconds

        if clock == 0:
            if not diagnostic_printed:
                node.get_logger().warning(
                    'Симуляционное время пока равно нулю'
                )
                diagnostic_printed = True
            continue

        try:
            recorder.buffer.lookup_transform(
                'map',
                'base_link_gt',
                rclpy.time.Time()
            )
            node.get_logger().info(
                f'Ground Truth TF получен, clock={clock / 1e9:.2f}'
            )
            return True

        except Exception as error:
            if not diagnostic_printed:
                node.get_logger().warning(
                    f'/clock работает, но TF недоступен: {error}'
                )
                diagnostic_printed = True

    node.get_logger().error(
        'Истекло время ожидания /clock и Ground Truth TF'
    )
    return False


def create_summary_writer(path):
    file_exists = os.path.exists(path)

    file = open(path, 'a', newline='')
    writer = csv.writer(file)

    if not file_exists:
        writer.writerow([
            'run',
            'action_status',
            'waypoints_reached',
            'waypoint_times_s',
            'collisions',
            'final_x',
            'final_y',
            'final_distance',
            'navigation_time_s',
            'timeout',
            'success'
        ])

    return file, writer

def wait_for_lifecycle_active(node, recorder, node_name, timeout):
    service_name = f'/{node_name}/get_state'
    state_client = node.create_client(GetState, service_name)

    deadline = time.monotonic() + timeout
    last_state = None

    try:
        while time.monotonic() < deadline:

            if not state_client.service_is_ready():
                spin_nodes(node, recorder, timeout=0.1)
                continue

            future = state_client.call_async(GetState.Request())

            while not future.done() and time.monotonic() < deadline:
                spin_nodes(node, recorder, timeout=0.1)

            if not future.done():
                break

            try:
                response = future.result()
            except Exception as error:
                node.get_logger().warning(
                    f'Не удалось получить состояние {node_name}: {error}'
                )
                continue

            if response is not None:
                state = response.current_state

                if state.id == 3:
                    node.get_logger().info(
                        f'{node_name} активен: {state.label}'
                    )
                    return True

                if state.label != last_state:
                    node.get_logger().info(
                        f'Ожидаем активации {node_name}, '
                        f'текущее состояние: {state.label}'
                    )
                    last_state = state.label

            spin_nodes(node, recorder, timeout=0.2)

        node.get_logger().error(
            f'Истекло время ожидания активации {node_name}'
        )
        return False

    finally:
        node.destroy_client(state_client)


def run_one_experiment(node, run_id, results_dir):
    share = get_package_share_directory(PACKAGE)
    launch_file = os.path.join(
        share, 'launch', 'navigation.launch.py'
    )

    log_path = os.path.join(
        results_dir, f'run_{run_id:02d}_launch.log'
    )
    trajectory_path = os.path.join(
        results_dir, f'run_{run_id:02d}_trajectory.csv'
    )

    process = None
    recorder = None

    action_status = 'NOT_STARTED'
    timed_out = False
    navigation_time = 0.0
    final_x = float('nan')
    final_y = float('nan')
    final_distance = float('inf')

    try:
        with open(log_path, 'w') as log_file:
            process = subprocess.Popen(
                ['ros2', 'launch', PACKAGE, 'navigation.launch.py'],
                stdout=log_file,
                stderr=subprocess.STDOUT,
                start_new_session=True
            )

        recorder = ExperimentRecorder(
            run_id,
            trajectory_path,
            WAYPOINTS,
            WAYPOINT_RADIUS
        )
        node.get_logger().info('Этап 1: рекордер создан')

        client = ActionClient(
            node,
            NavigateThroughPoses,
            '/navigate_through_poses'
        )
        node.get_logger().info('Этап 2: ActionClient создан')

        node.get_logger().info(
            f'Запуск эксперимента {run_id}/{RUNS}'
        )

        # Wait for Nav2 action server.
        deadline = time.monotonic() + STARTUP_TIMEOUT
        server_ready = False

        while time.monotonic() < deadline:
            spin_nodes(node, recorder, timeout=0.1)

            if client.wait_for_server(timeout_sec=0.1):
                server_ready = True
                break

        if not server_ready:
            action_status = 'ACTION_SERVER_TIMEOUT'
            return make_result(
                run_id, action_status, recorder,
                final_x, final_y, final_distance,
                navigation_time, True
            )
        node.get_logger().info('Этап 3: Nav2 action-сервер найден')
        # Wait until simulation clock and Ground Truth TF are ready.
        if not wait_for_clock_and_tf(
            node, recorder, STARTUP_TIMEOUT
        ):
            action_status = 'GROUND_TRUTH_TIMEOUT'
            return make_result(
                run_id, action_status, recorder,
                final_x, final_y, final_distance,
                navigation_time, True
            )
        node.get_logger().info('Этап 4: симуляционное время и Ground Truth TF доступны')
        if not wait_for_lifecycle_active(
            node,
            recorder,
            'bt_navigator',
            STARTUP_TIMEOUT
        ):
            action_status = 'NAV2_NOT_ACTIVE'
            return make_result(
                run_id, action_status, recorder,
                final_x, final_y, final_distance,
                navigation_time, True
            )

        node.get_logger().info(
            'Этап 4.5: Nav2 полностью активен, можно отправлять маршрут'
        )
        goal = NavigateThroughPoses.Goal()
        goal.poses = [
            make_pose(node, x, y, yaw)
            for (x, y), yaw in zip(WAYPOINTS, YAW_ANGLES)
        ]

        # The experiment timer starts immediately before sending the goal.
        recorder.start()
        start_time = (
            node.get_clock().now().nanoseconds / 1e9
        )

        send_future = client.send_goal_async(goal)
        node.get_logger().info('Этап 5: цель отправлена, ожидаем подтверждения Nav2')
        wall_deadline = time.monotonic() + 30.0

        while not send_future.done():
            spin_nodes(node, recorder, timeout=0.05)


            if time.monotonic() > wall_deadline:
                action_status = 'GOAL_SEND_TIMEOUT'
                return make_result(
                    run_id, action_status, recorder,
                    final_x, final_y, final_distance,
                    navigation_time, True
                )

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            action_status = 'GOAL_REJECTED'
            return make_result(
                run_id, action_status, recorder,
                final_x, final_y, final_distance,
                navigation_time, False
            )

        result_future = goal_handle.get_result_async()

        while not result_future.done():
            spin_nodes(node, recorder, timeout=0.05)
            recorder.sample()

            now = node.get_clock().now().nanoseconds / 1e9
            navigation_time = now - start_time

            if navigation_time >= NAVIGATION_TIMEOUT:
                timed_out = True
                action_status = 'TIMEOUT'
                goal_handle.cancel_goal_async()
                break

            if process.poll() is not None:
                action_status = 'SIMULATION_STOPPED'
                break

        if timed_out:
            # Allow the cancellation request to be processed.
            for _ in range(20):
                spin_nodes(node, recorder, timeout=0.05)
        elif action_status == 'NOT_STARTED':
            wrapped_result = result_future.result()
            status = wrapped_result.status

            if status == GoalStatus.STATUS_SUCCEEDED:
                action_status = 'SUCCEEDED'
            elif status == GoalStatus.STATUS_CANCELED:
                action_status = 'CANCELED'
            else:
                action_status = f'FAILED_{status}'

        recorder.sample()

        now = node.get_clock().now().nanoseconds / 1e9
        navigation_time = now - start_time

        if recorder.last_pose is not None:
            final_x, final_y, _ = recorder.last_pose
            final_distance = math.hypot(
                final_x - WAYPOINTS[-1][0],
                final_y - WAYPOINTS[-1][1]
            )

        return make_result(
            run_id, action_status, recorder,
            final_x, final_y, final_distance,
            navigation_time, timed_out
        )

    except Exception as error:
        node.get_logger().error(
            f'Ошибка эксперимента {run_id}: {error}',
            exc_info=True
        )
        action_status = 'EXCEPTION'
        raise

    finally:
        if recorder is not None:
            executor = getattr(node, '_experiment_executor', None)

            if (
                executor is not None
                and getattr(node, '_experiment_recorder', None) is recorder
            ):
                executor.remove_node(recorder)
                node._experiment_recorder = None

            recorder.close()
            recorder.destroy_node()

        stop_process(process)


def make_result(run_id, action_status, recorder,
                final_x, final_y, final_distance,
                navigation_time, timed_out):

    reached = len(recorder.arrival_times)
    collision_count = len(recorder.collisions)

    success = (
        reached == len(WAYPOINTS)
        and action_status == 'SUCCEEDED'
        and final_distance <= WAYPOINT_RADIUS
        and collision_count == 0
        and not timed_out
        and navigation_time <= NAVIGATION_TIMEOUT
    )

    return {
        'run': run_id,
        'action_status': action_status,
        'waypoints_reached': reached,
        'waypoint_times_s': recorder.arrival_times,
        'collisions': collision_count,
        'final_x': final_x,
        'final_y': final_y,
        'final_distance': final_distance,
        'navigation_time_s': navigation_time,
        'timeout': timed_out,
        'success': success
    }


def main(args=None):
    rclpy.init(args=args)

    node = rclpy.create_node(
        'run_experiments',
        parameter_overrides=[
            rclpy.parameter.Parameter(
                'use_sim_time',
                rclpy.Parameter.Type.BOOL,
                True
            )
        ]
    )

    package_dir = os.path.dirname(
        os.path.dirname(os.path.realpath(__file__))
    )
    results_dir = os.path.join(package_dir, 'results')
    os.makedirs(results_dir, exist_ok=True)

    summary_path = os.path.join(
        results_dir, 'experiments_summary.csv'
    )

    summary_file = open(summary_path, 'w', newline='')
    summary_writer = csv.writer(summary_file)

    summary_writer.writerow([
        'run',
        'action_status',
        'waypoints_reached',
        'waypoint_times_s',
        'collisions',
        'final_x',
        'final_y',
        'final_distance',
        'navigation_time_s',
        'timeout',
        'success'
    ])

    try:
        for run_id in range(1, RUNS + 1):
            node.get_logger().info(
                f'Начинаем эксперимент {run_id}/{RUNS}'
            )

            result = run_one_experiment(
                node, run_id, results_dir
            )

            summary_writer.writerow([
                result['run'],
                result['action_status'],
                result['waypoints_reached'],
                json.dumps(result['waypoint_times_s']),
                result['collisions'],
                result['final_x'],
                result['final_y'],
                result['final_distance'],
                result['navigation_time_s'],
                result['timeout'],
                result['success']
            ])
            summary_file.flush()

            node.get_logger().info(
                f"Эксперимент {run_id}: "
                f"{'УСПЕХ' if result['success'] else 'НЕУДАЧА'}"
            )

            node.get_logger().info(
                f"Достигнуто точек: "
                f"{result['waypoints_reached']}/4; "
                f"столкновений: {result['collisions']}"
            )

            if run_id < RUNS:
                time.sleep(3.0)

    except KeyboardInterrupt:
        node.get_logger().warning(
            'Эксперименты прерваны пользователем.'
        )

    finally:
        summary_file.close()

        if rclpy.ok():
            executor = getattr(node, '_experiment_executor', None)

            if executor is not None:
                executor.shutdown()

            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
