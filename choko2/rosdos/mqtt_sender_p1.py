import rclpy
from rclpy.node import Node
import paho.mqtt.client as mqtt

class MqttSender(Node):
    def __init__(self):
        super().__init__('mqtt_sender')
        
        # 1. Configurar el cliente MQTT
        self.mqtt_client = mqtt.Client()
        
        # 2. Conectar al Broker (usaremos el nombre del contenedor "broker")
        self.get_logger().info('Conectando al broker MQTT...')
        self.mqtt_client.connect("172.29.154.140", 1883, 60)
        
        # 3. Crear un timer en ROS 2 para enviar el mensaje cada 2 segundos
        self.timer = self.create_timer(2.0, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        # El topic al que Node-RED estará suscrito
        topic = "pruebas"
        mensaje = f"Hola Node-RED, soy ROS 2. Mensaje: {self.i}"
        
        # Publicar por MQTT
        self.mqtt_client.publish(topic, mensaje)
        self.get_logger().info(f'Enviado por MQTT: "{mensaje}"')
        
        self.i += 1

def main(args=None):
    rclpy.init(args=args)
    nodo = MqttSender()
    rclpy.spin(nodo)
    nodo.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

