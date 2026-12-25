import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class SimpleSender(Node):
    def __init__(self):
        super().__init__('simple_sender')
        self.publisher_ = self.create_publisher(String, 'zerotier_chat', 10)
        timer_period = 1.0  
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        msg = String()
        msg.data = f'Mensaje remoto por ZeroTier: {self.i}'
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publicando: "{msg.data}"')
        self.i += 1

def main(args=None):
    rclpy.init(args=args)
    simple_sender = SimpleSender()
    rclpy.spin(simple_sender)
    simple_sender.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
