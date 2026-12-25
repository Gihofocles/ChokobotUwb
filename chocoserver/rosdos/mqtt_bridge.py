#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data  # <-- NUEVO: Importación del perfil QoS
import paho.mqtt.client as mqtt
import json
from std_msgs.msg import String
from rosidl_runtime_py import message_to_ordereddict
from importlib import import_module

class Ros2MqttBridge(Node):
    def __init__(self):
        super().__init__('ros2_mqtt_bridge')
        
        # --- Configuración MQTT ---
        self.mqtt_broker = "localhost" 
        self.mqtt_port = 1883
        self.mqtt_client = mqtt.Client()
        
        self.mqtt_client.on_message = self.on_mqtt_message
        self.mqtt_client.connect(self.mqtt_broker, self.mqtt_port)
        
        # Suscripciones MQTT
        self.mqtt_client.subscribe("uicomands")
        self.mqtt_client.subscribe("choko/mission") 
        # Suscripción a los comandos de los servos de los robots desde MQTT
        self.mqtt_client.subscribe("robot1/choko/servo")
        self.mqtt_client.subscribe("robot2/choko/servo")
        
        self.mqtt_client.loop_start()

        # --- Publishers ROS 2 (MQTT -> ROS 2) ---
        self.pub_instructions_r1 = self.create_publisher(String, '/robot1/choko/instructions', 10)
        self.pub_instructions_r2 = self.create_publisher(String, '/robot2/choko/instructions', 10)
        self.pub_choko_mission = self.create_publisher(String, '/choko/mission', 10)
        
        # Publishers para los servos de robot1 y robot2 en ROS 2
        self.pub_servo_r1 = self.create_publisher(String, '/robot1/choko/servo', 10)
        self.pub_servo_r2 = self.create_publisher(String, '/robot2/choko/servo', 10)

        # --- Estado del Bridge (ROS -> MQTT) ---
        self.subscriptions_dict = {}
        # Exclusión para evitar bucles (eco)
        self.excluded_topics = [
            '/parameter_events', 
            '/rosout', 
            '/robot1/choko/instructions', 
            '/robot2/choko/instructions',
            '/choko/mission',
            '/robot1/choko/servo',
            '/robot2/choko/servo'
        ]
        
        self.create_timer(2.0, self.discover_topics)
        self.get_logger().info("Bridge iniciado. Escuchando comandos, misiones y servos en MQTT.")

    def on_mqtt_message(self, client, userdata, msg):
        """Maneja los comandos que vienen de MQTT hacia ROS 2"""
        try:
            payload = msg.payload.decode('utf-8')
            
            # --- CASO 1: Comandos directos de UI (Manual) ---
            if msg.topic == "uicomands":
                self.get_logger().info(f"Comando UI: {payload}")
                if '/' in payload:
                    robot_name, command = payload.split('/', 1)
                    ros_msg = String(data=command)
                    
                    if robot_name == "robot1":
                        self.pub_instructions_r1.publish(ros_msg)
                    elif robot_name == "robot2":
                        self.pub_instructions_r2.publish(ros_msg)
                else:
                    self.get_logger().warn("Formato UI inválido. Use 'robot/comando'")

            # --- CASO 2: Misiones completas (JSON para el Secuenciador) ---
            elif msg.topic == "choko/mission":
                self.get_logger().info("📥 Nueva misión recibida vía MQTT. Reenviando a ROS 2...")
                ros_msg = String(data=payload)
                self.pub_choko_mission.publish(ros_msg)

            # --- CASO 3: Control de Servos (Robot 1 y Robot 2) ---
            elif msg.topic == "robot1/choko/servo":
                self.get_logger().info(f"Servo Robot 1: {payload}")
                ros_msg = String(data=payload)
                self.pub_servo_r1.publish(ros_msg)

            elif msg.topic == "robot2/choko/servo":
                self.get_logger().info(f"Servo Robot 2: {payload}")
                ros_msg = String(data=payload)
                self.pub_servo_r2.publish(ros_msg)

        except Exception as e:
            self.get_logger().error(f"Error procesando mensaje MQTT en tópico {msg.topic}: {e}")

    # --- Lógica de descubrimiento dinámico (ROS -> MQTT) ---
    def discover_topics(self):
        topic_list = self.get_topic_names_and_types()
        for topic_name, topic_types in topic_list:
            if topic_name in self.subscriptions_dict or topic_name in self.excluded_topics:
                continue
            topic_type_str = topic_types[0]
            self.create_dynamic_subscription(topic_name, topic_type_str)

    def create_dynamic_subscription(self, topic_name, topic_type_str):
        try:
            module_path, _, class_name = topic_type_str.replace('/', '.').rpartition('.')
            module = import_module(module_path)
            msg_class = getattr(module, class_name)

            sub = self.create_subscription(
                msg_class,
                topic_name,
                lambda msg, tn=topic_name: self.ros_callback(msg, tn),
                qos_profile_sensor_data  # <-- CAMBIO CLAVE: Usa QoS de sensores (Best Effort)
            )
            self.subscriptions_dict[topic_name] = sub
            self.get_logger().info(f"Suscrito a: {topic_name} [{topic_type_str}]")
        except Exception as e:
            self.get_logger().error(f"No se pudo suscribir a {topic_name}: {e}")

    def ros_callback(self, msg, topic_name):
        try:
            msg_dict = message_to_ordereddict(msg)
            payload = json.dumps(msg_dict)
            mqtt_topic = f"ros2{topic_name}"
            self.mqtt_client.publish(mqtt_topic, payload)
        except Exception as e:
            self.get_logger().error(f"Error reenviando {topic_name}: {e}")

def main():
    rclpy.init()
    node = Ros2MqttBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.mqtt_client.loop_stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()