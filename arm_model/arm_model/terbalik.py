import math
import rclpy
import rclpy.time
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from builtin_interfaces.msg import Time


class InverseKinematicsNode(Node):
    def __init__(self):
        super().__init__('ik_node')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.last_angles = None

        self.kering_slider = 0.0
        self.joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback, 10
        )

        Publish = self.create_publisher(JointState, '/joint_states', 10)

        self.l1 = 0.9  
        self.l2 = 0.7  
        self.l3 = 0.5  
        self.l4 = 0.3

    def joint_state_callback(self, msg):
        if 'kering' in msg.name:
            idx = msg.name.index('kering')
            self.kering_slider = msg.position[idx]

    def solve_ik_3dof(self, x, y, z, kering_positif=True):  
        # Mencari sudut untuk joint pertama (pinggul)
        theta1 = math.atan2(-y, z)

        # Mencari sudut untuk joint kedua (paha)
        r_yz = math.copysign(math.sqrt(y**2 + z**2), z) if z != 0 else abs(y)
        dz = r_yz - self.l2
        a  = math.sqrt(x**2 + dz**2)

        max_reach = self.l3 + self.l4
        min_reach = abs(self.l3 - self.l4)
        if a > max_reach:
            a = max_reach
        elif a < min_reach:
            a = min_reach
        if a == 0:
            a = 1e-6 

        theta_f1 = math.atan2(x, dz)
        cos_f2 = (self.l3**2 + a**2 - self.l4**2) / (2 * a * self.l3)
        cos_f2 = max(-1.0, min(1.0, cos_f2))
        theta_f2 = math.acos(cos_f2)
        theta2 = theta_f1 - theta_f2

        # Mencari sudut untuk joint ketiga (kering)
        cos_t = (self.l3**2 + self.l4**2 - a**2) / (2 * self.l3 * self.l4)
        cos_t = max(-1.0, min(1.0, cos_t))
        kering = math.pi - math.acos(cos_t)

        if kering_positif:
            theta2 = theta_f1 - theta_f2
            theta3 = kering
        else:
            theta2 = theta_f1 + theta_f2
            theta3 = -1 * (kering)

        return theta1, theta2, theta3

    def timer_callback(self):
        try:
            t = self.tf_buffer.lookup_transform('base_link', 'link_5', rclpy.time.Time())
            self.target_x = t.transform.translation.x
            self.target_y = t.transform.translation.y
            self.target_z = t.transform.translation.z - self.l1

            kering_positif = (self.kering_slider >= 0)
            angles = self.solve_ik_3dof(self.target_x, self.target_y, self.target_z, kering_positif=kering_positif)

            rounded = tuple(round(a, 3) for a in angles)
            if rounded != self.last_angles:
                self.last_angles = rounded
                print(f'\rPinggul: {angles[0]:.3f}, Paha: {angles[1]:.3f}, Kering: {angles[2]:.3f}', end = ' ')
                flush=True

        except Exception as e:
            self.get_logger().warn(f'Gagal mendapatkan transformasi: {e}')
            return

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position = angles

def main(args=None):
    rclpy.init(args=args)
    node = InverseKinematicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()