import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')

        self.declare_parameter('linear_speed', 0.12)
        self.declare_parameter('angular_speed', 0.08)
        self.declare_parameter('laps', 4)

        self.v = float(self.get_parameter('linear_speed').value)
        self.w = float(self.get_parameter('angular_speed').value)
        self.laps = int(self.get_parameter('laps').value)

        if self.v <= 0.0 or self.w <= 0.0 or self.laps < 1:
            raise ValueError('Скорости и число кругов должны быть положительными')

        self.duration = self.laps * 2.0 * math.pi / self.w
        self.start_time = None
        self.finished = False

        self.publisher = self.create_publisher(
            TwistStamped, '/cmd_vel', 10
        )
        self.timer = self.create_timer(0.05, self.control)

        self.get_logger().info(
            f'Подготовка: {self.laps} кругов, '
            f'радиус {self.v / self.w:.2f} м, '
            f'время движения {self.duration:.1f} с'
        )

    def publish_velocity(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.publisher.publish(msg)

    def control(self):
        now = self.get_clock().now()

        if self.start_time is None:
            self.start_time = now
            self.get_logger().info('Начало движения')

        elapsed = (now - self.start_time).nanoseconds / 1e9

        if elapsed < self.duration:
            self.publish_velocity(self.v, self.w)
        else:
            self.publish_velocity(0.0, 0.0)
            if not self.finished:
                self.finished = True
                self.get_logger().info(
                    f'Движение завершено: {self.laps} кругов'
                )


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        if rclpy.ok():
            try:
                node.publish_velocity(0.0, 0.0)
            except Exception:
                pass

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
