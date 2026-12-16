
import json
import os

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_matrix


class GroundTruth:
    def init(self, webots_node, properties):
        self.supervisor = webots_node.robot
        self.robot = self.supervisor.getFromDef('TURTLEBOT')

        if self.robot is None:
            raise RuntimeError('The scene must contain DEF TURTLEBOT')

        if not rclpy.ok():
            rclpy.init(args=None)

        self.node = rclpy.create_node('ground_truth')
        self.clock_publisher = self.node.create_publisher(
            Clock, '/clock', 10
        )
        self.broadcaster = TransformBroadcaster(self.node)

        self.collision_publisher = self.node.create_publisher(
            String, '/ground_truth/collisions', 10
        )

        self.robot.enableContactPointsTracking(32, True)

        self.obstacle_ids = set()
        for name in ('OBSTACLE_10', 'OBSTACLE_01'):
            obstacle = self.supervisor.getFromDef(name)
            if obstacle is not None:
                self.obstacle_ids.add(obstacle.getId())

        self.reported_contacts = set()

        if len(self.obstacle_ids) != 2:
            self.node.get_logger().warning(
                'Could not find both obstacles by DEF name. '
                'Collision detection is not fully configured.'
            )

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)

        stamp = Time(seconds=self.supervisor.getTime()).to_msg()
        self.clock_publisher.publish(Clock(clock=stamp))

        pose = np.array(self.robot.getPose()).reshape(4, 4)
        quaternion = quaternion_from_matrix(pose)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link_gt'

        translation = transform.transform.translation
        translation.x = float(pose[0, 3])
        translation.y = float(pose[1, 3])
        translation.z = float(pose[2, 3])

        rotation = transform.transform.rotation
        rotation.x = float(quaternion[0])
        rotation.y = float(quaternion[1])
        rotation.z = float(quaternion[2])
        rotation.w = float(quaternion[3])

        self.broadcaster.sendTransform(transform)

        contacts = self.robot.getContactPoints(True)
        current_contacts = set()

        for contact in contacts:
            node_id = contact.getNodeId()

            if node_id in self.obstacle_ids:
                current_contacts.add(node_id)

        for node_id in current_contacts - self.reported_contacts:
            message = String()
            message.data = json.dumps({
                'time': float(self.supervisor.getTime()),
                'obstacle_node_id': int(node_id),
                'point': [float(v) for v in next(
                    c.getPoint() for c in contacts
                    if c.getNodeId() == node_id
                )]
            })
            self.collision_publisher.publish(message)

        self.reported_contacts = current_contacts
