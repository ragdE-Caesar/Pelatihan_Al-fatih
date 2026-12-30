import time

import rclpy
from rclpy.node import Node
import numpy as np
from std_msgs.msg import Float64MultiArray

from .lokyIP import lokyIK
from .lokyBC import lockBC

PUBLISH_PERIOD = 0.05 # dalam sekon

class LokyPublisher(Node):
    def __init__(self):
        super().__init__('Loky_publisher')
        self.publisher = self.create_publisher(Float64MultiArray, '/leg_controller/commands', 10)

        p0 = np.array([0.10, -0.04, -0.07])
        p1 = np.array([0.10, -0.02, -0.04])
        p2 = np.array([0.10, 0.02, -0.04])
        p3 = np.array([0.10, 0.04, -0.07])

        point_count = 100
        self.bezier_points = lockBC(p0, p1, p2, p3, point_count) 
        self.point_index = 0

        self.get_logger().info('Trajectory Publisher Node has been started.')
        self.timer = self.create_timer(PUBLISH_PERIOD, self.publish_joints)
  
        while rclpy.ok() and self.publisher.get_subscription_count() == 0:
            self.get_logger().info('Menunggu subscriber...', throttle_duration_sec=2.0)
            time.sleep(0.1)

        self.get_logger().info('Subscriber connected!')

    def publish_joints(self):
        msg = Float64MultiArray()
        x, y, z = self.bezier_points[self.point_index]
        q_pinggul, q_paha, q_kering = lokyIK(x, y, z)

        msg.data = [q_pinggul, q_paha, q_kering] * 6
        self.publisher.publish(msg)

        self.point_index = (self.point_index + 1) % len(self.bezier_points)


def main(args=None):
    rclpy.init(args=args)

    node = LokyPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
