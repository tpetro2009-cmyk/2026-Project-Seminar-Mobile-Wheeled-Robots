import csv
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class ExperimentRecorder(Node):
    """Records ground-truth trajectory and experiment events."""

    def __init__(self, run_id, output_file, waypoints,
                 waypoint_radius=0.25):
        super().__init__(
            f'experiment_recorder_{run_id}',
            parameter_overrides=[
                rclpy.parameter.Parameter(
                    'use_sim_time',
                    rclpy.Parameter.Type.BOOL,
                    True
                )
            ]
        )

        self.run_id = run_id
        self.waypoints = waypoints
        self.waypoint_radius = waypoint_radius

        self.buffer = Buffer()
        self.listener = TransformListener(
            self.buffer,
            self,
            spin_thread=False
        )

        self.start_time = None
        self.current_target = 0
        self.arrival_times = []
        self.collisions = []
        self.last_pose = None
        self.last_sample_time_ns = None

        self.collision_sub = self.create_subscription(
            String,
            '/ground_truth/collisions',
            self.collision_callback,
            10
        )

        self.file = open(output_file, 'w', newline='')
        self.writer = csv.writer(self.file)

        self.writer.writerow([
            'time',
            'gt_x',
            'gt_y',
            'gt_yaw',
            'target_index',
            'collisions'
        ])

    @staticmethod
    def yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def collision_callback(self, msg):
        try:
            event = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            event = {'message': msg.data}

        self.collisions.append(event)

    def start(self):
        self.start_time = self.get_clock().now().nanoseconds / 1e9

    def sample(self):
        if self.start_time is None:
            return

        try:
            transform = self.buffer.lookup_transform(
                'map',
                'base_link_gt',
                Time()
            )
        except Exception:
            return

        position = transform.transform.translation
        rotation = transform.transform.rotation

        x = float(position.x)
        y = float(position.y)
        yaw = self.yaw_from_quaternion(rotation)

        now_ns = self.get_clock().now().nanoseconds

        if now_ns == self.last_sample_time_ns:
            return

        elapsed = now_ns / 1e9 - self.start_time

        if elapsed < 0.0:
            return

        self.last_sample_time_ns = now_ns

        self.last_pose = (x, y, yaw)

        # Sequential waypoint arrival detection using ground truth.
        if self.current_target < len(self.waypoints):
            target_x, target_y = self.waypoints[self.current_target]

            distance = math.hypot(
                x - target_x,
                y - target_y
            )

            if distance <= self.waypoint_radius:
                self.arrival_times.append(elapsed)
                self.get_logger().info(
                    f'Waypoint {self.current_target + 1} reached '
                    f'at {elapsed:.2f} s'
                )
                self.current_target += 1

        self.writer.writerow([
            elapsed,
            x,
            y,
            yaw,
            self.current_target,
            len(self.collisions)
        ])
        self.file.flush()

    def close(self):
        self.file.close()
