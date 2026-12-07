import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class DemoMotion(Node):
    def __init__(self):
        super().__init__('demo_motion')
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.timer = self.create_timer(0.02, self.tick)    # 50 Hz
        self.t = 0.0

    def tick(self):
        t = self.t
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        msg.position = [
            1.2 * math.sin(0.5 * t),          # q1 : la base tourne
            -0.5 + 0.4 * math.sin(0.7 * t),   # q2 : l'epaule
            0.6 * math.sin(0.9 * t),          # q3 : le coude
            1.5 * math.sin(1.1 * t),          # q4 : rotation de l'avant-bras
            0.8 + 0.5 * math.sin(1.3 * t),    # q5 : flexion du poignet
            2.0 * math.sin(1.5 * t),          # q6 : rotation de l'outil
        ]
        self.pub.publish(msg)
        self.t += 0.02


def main():
    rclpy.init()
    node = DemoMotion()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
