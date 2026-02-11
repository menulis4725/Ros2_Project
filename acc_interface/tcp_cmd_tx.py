import socket
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class TcpCmdTx(Node):
    def __init__(self):
        super().__init__('tcp_cmd_tx')

        self.declare_parameter('pi_ip', '172.20.10.2')
        self.declare_parameter('pi_port', 9001)

        self.pi_ip = self.get_parameter('pi_ip').get_parameter_value().string_value
        self.pi_port = int(self.get_parameter('pi_port').get_parameter_value().integer_value)

        self.sub = self.create_subscription(String, '/acc/cmd', self.on_cmd, 10)
        self.get_logger().info(f'TCP CMD TX -> {self.pi_ip}:{self.pi_port} topic=/acc/cmd')

    def on_cmd(self, msg: String):
        cmd = (msg.data or '').strip()
        if not cmd:
            return
        try:
            with socket.create_connection((self.pi_ip, self.pi_port), timeout=1.0) as s:
                s.sendall((cmd + '\n').encode('utf-8'))
            self.get_logger().info(f'Sent: {cmd}')
        except Exception as e:
            self.get_logger().error(f'Failed sending "{cmd}" to {self.pi_ip}:{self.pi_port} : {e}')

def main():
    rclpy.init()
    node = TcpCmdTx()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
