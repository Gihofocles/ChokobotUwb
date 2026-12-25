import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class SimpleReceiver(Node):
    def __init__(self):
        super().__init__('simple_receiver')
        # Se suscribe al topic 'zerotier_chat' esperando mensajes tipo String
        self.subscription = self.create_subscription(
            String,
            'zerotier_chat',
            self.listener_callback,
            10)
        self.subscription  # Esto es solo para evitar advertencias de Python sobre variables sin usar

    def listener_callback(self, msg):
        # Cada vez que llega un mensaje, lo imprime en la terminal
        self.get_logger().info(f'Recibido desde la VPN: "{msg.data}"')

def main(args=None):
    rclpy.init(args=args)
    simple_receiver = SimpleReceiver()
    
    # Mantiene el nodo vivo escuchando infinitamente
    rclpy.spin(simple_receiver)
    
    # Código de limpieza al cerrar
    simple_receiver.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
