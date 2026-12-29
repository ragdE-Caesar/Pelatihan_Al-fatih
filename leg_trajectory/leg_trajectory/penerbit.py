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


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.publisher = self.create_publisher(Float64MultiArray, COMMAND_TOPIC, 10)

        self.joint_names = JOINT_NAMES
        self.get_logger().info('Trajectory Publisher Node has been started.')

        while rclpy.ok() and self.publisher.get_subscription_count() == 0:
            self.get_logger().info('Menunggu subscriber...', throttle_duration_sec=2.0)
            time.sleep(0.1)

        self.get_logger().info('Subscriber connected!')

    def publish_joints(self):
        msg = Float64MultiArray()
        msg.data = [0.0, 0.0, 0.0]  # Initialize with zeros

        p0 = np.array([0.55, -0.45, -1.5])
        p1 = np.array([0.55, -0.2, -1.35])
        p2 = np.array([0.55, 0.2, -1.35])
        p3 = np.array([0.55, 0.45, -1.5])

        point_count = 100
        duration = 10.0
        bezier_points = Bezier(p0, p1, p2, p3, point_count)

        for index, (x, y, z) in enumerate(bezier_points):
            q_pinggul, q_paha, q_kering = rumus_ik_leg(x, y, z)

            msg.data = [q_pinggul, q_paha, q_kering]
            self.publisher.publish(msg)

            if index < point_count - 1:
                time.sleep(duration / (point_count - 1))


def main(args=None):
    rclpy.init(args=args)

    node = TrajectoryPublisher()
    node.publish_joints()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
