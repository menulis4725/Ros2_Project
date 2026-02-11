import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

class SetpointPub(Node):
    def __init__(self):
        super().__init__('setpoint_pub')
        self.pub = self.create_publisher(Float32, '/acc/v_set', 10)
        self.timer = self.create_timer(0.5, self.tick)
        self.v = 0.0

    def tick(self):
        msg = Float32()
        msg.data = self.v
        self.pub.publish(msg)
        self.get_logger().info(f'publish v_set={self.v:.2f}')

def main():
    rclpy.init()
    node = SetpointPub()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
