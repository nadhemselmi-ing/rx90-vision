import rclpy                          # la bibliothèque ROS 2 pour Python
from rclpy.node import Node           # la classe de base de tout nœud
from std_msgs.msg import String       # un type de message : une simple chaîne


class HelloRX90(Node):
    def __init__(self):
        super().__init__('hello_rx90')                                   # nom du nœud
        self.pub = self.create_publisher(String, 'rx90/status', 10)      # topic + file d'attente de 10
        self.timer = self.create_timer(1.0, self.tick)                   # appelle tick() toutes les 1 s
        self.count = 0

    def tick(self):
        msg = String()
        msg.data = f'RX90 pret, message n {self.count}'
        self.pub.publish(msg)                 # envoie le message sur le topic
        self.get_logger().info(msg.data)      # l'affiche aussi dans le terminal
        self.count += 1


def main():
    rclpy.init()               # démarre ROS 2
    node = HelloRX90()
    rclpy.spin(node)           # fait tourner le nœud jusqu'à Ctrl+C
    node.destroy_node()
    rclpy.shutdown()