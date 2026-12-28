import rclpy, time
from rclpy.duration import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .rumusIK import rumus_ik_leg

class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.publisher = self.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
        
        self.joint_names = ['joint_pinggul', 'joint_paha', 'joint_kering']
        self.get_logger().info("Trajectory Publisher Node has been started.")

        while rclpy.ok() and self.publisher.get_subscription_count() == 0:
            self.get_logger().info('Menunggu subscriber...', throttle_duration_sec=2.0)
            time.sleep(0.1)
        
        self.get_logger().info('Subscriber connected!')

    def publish_joints(self):

        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names

        """point = JointTrajectoryPoint()
        point.positions = [0.5, 0.5, 0.5]
        point.time_from_start = Duration(seconds=2.0).to_msg()

        point2 = JointTrajectoryPoint()
        point2.positions = [-0.6, 1. , 0.8]
        point2.time_from_start = Duration(seconds=3.0).to_msg()

        point3 = JointTrajectoryPoint()
        point3.positions = [0.0 , 0.0 , 0.0]
        point3.time_from_start = Duration(seconds=5.0).to_msg()

        msg.points = [point, point2, point3]
        self.publisher.publish(msg)
        time.sleep(0.2)"""

        waypoints_xyz = [
            (0.75,  0.25, -1.50,  2.0),   
            (0.75,  0.00, -1.50,  4.0),   
            (0.75, -0.25, -1.50,  6.0),   
            (0.75, -0.25, -1.35,  7.0),   
            (0.75,  0.00, -1.35,  8.5),   
            (0.75,  0.25, -1.35, 10.0),   
            (0.75,  0.25, -1.50, 11.0),
        ]

        for x, y, z, t_sec in waypoints_xyz:
            q_pinggul, q_paha, q_kering = rumus_ik_leg(x, y, z)

            point = JointTrajectoryPoint()
            point.positions = [q_pinggul, q_paha, q_kering]
            point.time_from_start = Duration(seconds=t_sec).to_msg()

            msg.points.append(point) # type: ignore

            self.publisher.publish(msg)
            self.get_logger().info(
                f'Trajectory terkirim: {len(msg.points)} titik. '
                f'rad: [{q_pinggul:.3f}, {q_paha:.3f}, {q_kering:.3f}]'
            )
            time.sleep(0.2)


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