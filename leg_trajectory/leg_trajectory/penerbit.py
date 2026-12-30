import time

import numpy as np
import rclpy
# from rclpy.duration import Duration
from rclpy.node import Node
# from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Float64MultiArray

from .bezier_c import Bezier
from .rumusIK import rumus_ik_leg


JOINT_NAMES = ['joint_pinggul', 'joint_paha', 'joint_kering']
COMMAND_TOPIC = '/joint_group_position_controller/commands'
PUBLISH_PERIOD = 0.05


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.publisher = self.create_publisher(Float64MultiArray, COMMAND_TOPIC, 10)

        self.joint_names = JOINT_NAMES
        p0 = np.array([0.55, -0.45, -1.5])
        p1 = np.array([0.55, -0.2, -1.35])
        p2 = np.array([0.55, 0.2, -1.35])
        p3 = np.array([0.55, 0.45, -1.5])

        point_count = 100
        self.bezier_points = Bezier(p0, p1, p2, p3, point_count)
        self.point_index = 0
        self.direction = 1

        self.get_logger().info('Trajectory Publisher Node has been started.')
        self.timer = self.create_timer(PUBLISH_PERIOD, self.publish_joints)

        while rclpy.ok() and self.publisher.get_subscription_count() == 0:
            self.get_logger().info('Menunggu subscriber...', throttle_duration_sec=2.0)
            time.sleep(0.1)

        self.get_logger().info('Subscriber connected!')

    def publish_joints(self):
        msg = Float64MultiArray()
        x, y, z = self.bezier_points[self.point_index]
        q_pinggul, q_paha, q_kering = rumus_ik_leg(x, y, z)

        msg.data = [q_pinggul, q_paha, q_kering]
        self.publisher.publish(msg)

        self.point_index = (self.point_index + 1) % len(self.bezier_points)
        self.point_index += self.direction
        if self.point_index == len(self.bezier_points) - 1:
            self.direction = -1
        elif self.point_index == 0:
            self.direction = 1


def main(args=None):
    rclpy.init(args=args)

    node = TrajectoryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
