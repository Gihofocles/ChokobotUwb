#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import serial
import math
import re
from std_msgs.msg import Float32, String
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

def euler_to_quaternion(roll, pitch, yaw):
    """Convierte angulos a cuaterniones (roll, pitch, yaw) - Espera radianes"""
    qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
    qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
    qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    return [qx, qy, qz, qw]

class Esp32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_serial_bridge')

        # Configuración de parámetros
        self.declare_parameter('puerto_com', '/dev/ttyUSB0')
        self.declare_parameter('baudios', 230400)

        puerto_com = self.get_parameter('puerto_com').value
        baudios = self.get_parameter('baudios').value

        try:
            self.serial_port = serial.Serial(puerto_com, baudios, timeout=0.01)
            self.get_logger().info(f"✅ Conectado a ESP32 en {puerto_com}")
        except Exception as e:
            self.get_logger().error(f"❌ Error abriendo puerto serial: {e}")
            raise e

        # --- PUBLICADORES ---
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.ang_pub = self.create_publisher(Float32, 'imu/ang', 10)
        
        # 🆕 NUEVO PUBLICADOR: Transmite el ángulo de referencia inicial
        self.origen_pub = self.create_publisher(Float32, 'imu/origen', 10)
        
        self.raw_pub = self.create_publisher(String, 'imuenco/raw', 10)
        self.serial_pub = self.create_publisher(String, 'choko/serial', 10)
        
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        # --- SUSCRIPTORES ---
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_callback, 10)
        self.instr_sub = self.create_subscription(String, 'choko/instructions', self.instructions_callback, 10)
        
        # Escucha la odometría filtrada (EKF)
        self.odom_filtered_sub = self.create_subscription(
            Odometry, 
            'odometry/filtered', 
            self.odom_filtered_callback, 
            10
        )

        # Variables de control angular
        self.initial_yaw_deg = None  

        self.timer = self.create_timer(0.02, self.read_serial)

        self.current_imu = Imu()
        self.current_imu.header.frame_id = "imu_link"

        self.broadcast_imu_offset()

    def broadcast_imu_offset(self):
        """Define la posición física de la IMU respecto al centro del robot"""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'imu_link'
        t.transform.translation.x = -0.105
        t.transform.translation.y = 0.045
        t.transform.translation.z = 0.0
        q = euler_to_quaternion(0, 0, math.pi)
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.tf_static_broadcaster.sendTransform(t)

    def read_serial(self):
        """Lee datos del ESP32 y los procesa según su cabecera (ODOM/IMU)"""
        if self.serial_port.in_waiting > 0:
            try:
                line = self.serial_port.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    msg_serial = String()
                    msg_serial.data = line
                    self.serial_pub.publish(msg_serial)
                    self.raw_pub.publish(msg_serial)

                    match = re.search(r'(ODOM|IMU),([-\d.,]+)', line)
                    if match:
                        tipo = match.group(1)
                        datos_str = match.group(2)
                        partes = [tipo] + datos_str.split(',')

                        if tipo == "ODOM" and len(partes) >= 7:
                            self.publish_odometry(partes)
                        elif tipo == "IMU" and len(partes) >= 10:
                            self.publish_imu(partes)
            except:
                pass

    def instructions_callback(self, msg):
        comando = msg.data.strip()
        if comando.upper() == "READY":
            if self.serial_port and self.serial_port.is_open:
                self.get_logger().info("Recibido READY de ROS. Hardware OK. Enviando READYCHECK...")
                reply = String()
                reply.data = "READYCHECK"
                self.serial_pub.publish(reply)
            return

        try:
            comando_serial = comando + '\n'
            self.serial_port.write(comando_serial.encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f"Error enviando a serial: {e}")

    def publish_odometry(self, datos):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x = float(datos[1])
        msg.pose.pose.position.y = float(datos[2])
        yaw_odom = float(datos[3])
        
        q = euler_to_quaternion(0, 0, yaw_odom)
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]

        msg.twist.twist.linear.x = float(datos[4])
        msg.twist.twist.linear.y = float(datos[5])
        msg.twist.twist.angular.z = float(datos[6])
        
        msg.pose.covariance = [0.03, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1e9, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1e9, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1e9, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.08]
        self.odom_pub.publish(msg)

    def publish_imu(self, datos):
        self.current_imu.header.stamp = self.get_clock().now().to_msg()
        self.current_imu.linear_acceleration.x = float(datos[1]) * 9.81
        self.current_imu.linear_acceleration.y = float(datos[2]) * 9.81
        self.current_imu.linear_acceleration.z = float(datos[3]) * 9.81
        self.current_imu.angular_velocity.x = float(datos[4])
        self.current_imu.angular_velocity.y = float(datos[5])
        self.current_imu.angular_velocity.z = float(datos[6])

        yaw_grados = float(datos[9])
        p = math.radians(float(datos[7]))
        r = math.radians(float(datos[8]))
        y = math.radians(yaw_grados)
        q = euler_to_quaternion(r, p, y)

        self.current_imu.orientation.x = q[0]
        self.current_imu.orientation.y = q[1]
        self.current_imu.orientation.z = q[2]
        self.current_imu.orientation.w = q[3]
        self.imu_pub.publish(self.current_imu)

    # ⚙️ LOGICA SOLICITADA DE DOS TOPICOS INDEPENDIENTES
    def odom_filtered_callback(self, msg):
        """Procesa la orientación del EKF, la limpia y publica el dinámico y el origen por separado"""
        x = msg.pose.pose.orientation.x
        y = msg.pose.pose.orientation.y
        z = msg.pose.pose.orientation.z
        w = msg.pose.pose.orientation.w

        # 1. Obtener el Yaw actual absoluto en Radianes y pasarlo a Grados
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw_absolute_rad = math.atan2(siny_cosp, cosy_cosp)
        yaw_absolute_deg = math.degrees(yaw_absolute_rad)

        # 2. Normalizar el Yaw absoluto actual para limpiar discontinuidades de 180°
        # Esto hace que imu/ang no brinque feo de 179 a -179
        yaw_absolute_rad_norm = math.atan2(math.sin(yaw_absolute_rad), math.cos(yaw_absolute_rad))
        yaw_current_deg = math.degrees(yaw_absolute_rad_norm)

        # 3. Congelar el valor con el que arranca la primera muestra
        if self.initial_yaw_deg is None:
            self.initial_yaw_deg = yaw_current_deg
            self.get_logger().info(f"📍 Ángulo de origen congelado en imu/origen: {self.initial_yaw_deg:.2f}°")

        # 4. Publicar en imu/ang el Yaw actual limpio
        msg_ang = Float32()
        msg_ang.data = yaw_current_deg
        self.ang_pub.publish(msg_ang)

        # 5. Publicar en imu/origen la referencia estática inicial de encendido
        msg_origen = Float32()
        msg_origen.data = self.initial_yaw_deg
        self.origen_pub.publish(msg_origen)

    def cmd_callback(self, msg):
        linear_x = msg.linear.x
        angular_z = msg.angular.z
        if linear_x > 0.01:
            comando = f"f{linear_x:.2f}\n"
        elif linear_x < -0.01:
            comando = f"b{abs(linear_x):.2f}\n"
        elif angular_z > 0.01:
            comando = f"l{angular_z:.2f}\n"
        elif angular_z < -0.01:
            comando = f"r{abs(angular_z):.2f}\n"
        else:
            comando = "s0.0\n"
        self.serial_port.write(comando.encode('utf-8'))

def main():
    rclpy.init()
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.serial_port.is_open:
            node.serial_port.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()