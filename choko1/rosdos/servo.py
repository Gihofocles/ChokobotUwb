import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from gpiozero import AngularServo
from gpiozero.pins.pigpio import PiGPIOFactory
import time

class ServoController(Node):
    def __init__(self):
        # El nodo se registra globalmente como 'servo_node' (el namespace se lo da Docker)
        super().__init__('servo_node')
        
        # Configuración de hardware
        self.factory = PiGPIOFactory()
        
        # Inicializamos el servo en 65° (abrir) para evitar movimientos bruscos al arrancar
        self.servo = AngularServo(18, 
                                  initial_angle=65, 
                                  min_angle=0, 
                                  max_angle=180, 
                                  min_pulse_width=0.0005, 
                                  max_pulse_width=0.0025, 
                                  pin_factory=self.factory)

        # Le damos medio segundo para llegar a la posición inicial y cortamos la señal
        time.sleep(0.5)
        self.servo.detach()

        # Suscriptor al topic relativo (sin '/' al inicio) para que respete el namespace
        self.subscription = self.create_subscription(
            String,
            'choko/servo',
            self.listener_callback,
            10)
        
        self.get_logger().info('Servicio iniciado. Servo en posición de ABRIR por defecto.')

    def listener_callback(self, msg):
        comando = msg.data.lower()
        if comando == "cerrar":
            self.mover_a(92)
        elif comando == "abrir":
            self.mover_a(65)

    def mover_a(self, angulo):
        self.get_logger().info(f'Moviendo a {angulo}°')
        self.servo.angle = angulo
        time.sleep(0.5)
        self.servo.detach()

def main(args=None):
    rclpy.init(args=args)
    node = ServoController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()