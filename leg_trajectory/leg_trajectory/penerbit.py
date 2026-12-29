import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .bezier_c import Bezier
from .rumusIK import rumus_ik_leg


JOINT_NAMES = ['joint_pinggul', 'joint_paha', 'joint_kering']
TRAJECTORY_TOPIC = '/joint_trajectory_controller/joint_trajectory'


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.publisher = self.create_publisher(
            JointTrajectory,
            TRAJECTORY_TOPIC,
            10,
        )

        self.joint_names = JOINT_NAMES
        self.get_logger().info('Trajectory Publisher Node has been started.')

        while rclpy.ok() and self.publisher.get_subscription_count() == 0:
            self.get_logger().info(
                'Menunggu subscriber...',
                throttle_duration_sec=2.0,
            )
            time.sleep(0.1)

        self.get_logger().info('Subscriber connected!')

    def publish_joints(self):
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names

        p0 = np.array([0.55, -0.45, -1.2])  
        p1 = np.array([0.55, -0.2, -0.65])  
        p2 = np.array([0.55, 0.2, -0.65])    
        p3 = np.array([0.55, 0.45, -1.2])    
        
        point_count = 100
        duration = 10.0
        times = np.linspace(0.0, duration, point_count)
        bezier_points = Bezier(p0, p1, p2, p3, point_count)

        for (x, y, z), time_sec in zip(bezier_points, times):
            q_pinggul, q_paha, q_kering = rumus_ik_leg(x, y, z)

            point = JointTrajectoryPoint()
            point.positions = [q_pinggul, q_paha, q_kering]
            point.time_from_start = Duration(seconds=time_sec).to_msg()
            msg.points.append(point) # type: ignore

        self.publisher.publish(msg)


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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
