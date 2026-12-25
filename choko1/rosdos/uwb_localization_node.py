#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import Imu
import serial
import re
import time
import numpy as np
import math
from easy_trilateration.model import Circle
from easy_trilateration.least_squares import easy_least_squares

# ==========================================
# FILTRO DSP (Tu lÃ³gica original)
# ==========================================
class UWBFilter:
    def __init__(self, logger, window_size=7, jump_threshold=0.8, id_ancla="Ancla_X"):
        self.logger = logger
        self.window_size = window_size
        self.jump_threshold = jump_threshold
        self.id_ancla = id_ancla 
        self.history = []
        self.last_valid = None
        self.activo = True
        self.congelado = False
        self.tiempo_ultimo_bueno = time.time()  

    def update(self, new_val):
        t = time.time()
        if len(self.history) < 3:
            self.history.append(new_val)
            val = np.median(self.history)
            self.last_valid = val
            self.tiempo_ultimo_bueno = t
            return val

        if self.last_valid is not None:
            if abs(new_val - self.last_valid) > self.jump_threshold:
                if (t - self.tiempo_ultimo_bueno) > 0.3 and self.activo:
                    self.logger.warn(f"ALERTA: {self.id_ancla} ciega")
                    self.activo = False
                return self.last_valid
            else:
                self.tiempo_ultimo_bueno = t
                if not self.activo:
                    self.logger.info(f"INFO: {self.id_ancla} recuperada")
                    self.activo = True
        
        self.history.append(new_val)
        if len(self.history) > self.window_size:
            self.history.pop(0)

        if len(self.history) >= 5:
            if np.std(self.history) < 0.005:
                if not self.congelado:
                    self.logger.warn(f"FALLO: {self.id_ancla} congelada")
                    self.congelado = True
                    self.activo = False
            else:
                if self.congelado:
                    self.logger.info(f"INFO: {self.id_ancla} OK")
                    self.congelado = False
                    self.activo = True

        median_val = np.median(self.history)
        mean_val = np.mean(self.history)
        filtered = 0.7 * median_val + 0.3 * mean_val
        self.last_valid = filtered
        self.tiempo_ultimo_bueno = t
        return filtered

# ==========================================
# CORRECCIÃ“N DE ALTURA
# ==========================================
def corregir_altura(d, h, limite_minimo=0.05):
    if d is None: return None
    if d <= (h + 1e-6): return None
    rad = max(d**2 - h**2, 0.0)
    d2d = math.sqrt(rad)
    return max(d2d, limite_minimo)

# ==========================================
# NODO ROS 2
# ==========================================
class UwbLocalizationNode(Node):
    def __init__(self):
        super().__init__('uwb_localization_node')

        self.declare_parameter('puerto_com', '/dev/ttyUSB0')
        self.declare_parameter('baudios', 1000000)
        self.declare_parameter('altura_tag', 0.130)
        
        # Desplazamiento del Tag respecto al centro del robot (base_link)
        self.declare_parameter('offset_x', 0.10) # 10 cm adelante
        self.declare_parameter('offset_y', 0.0)  # 0 cm (centrado)

        self.altura_tag = self.get_parameter('altura_tag').value
        self.dx = self.get_parameter('offset_x').value
        self.dy = self.get_parameter('offset_y').value
        
        self.current_yaw = 0.0
        self.imu_ready = False 

        self.imu_sub = self.create_subscription(Imu, 'imu/data', self.imu_callback, 10)

        self.alturas_anclas = {"ID18": 0.940, "ID22": 0.945, "ID26": 0.945}
        self.anchors = {"ID18": (0.000, 0.000), "ID22": (2.905, 0.000), "ID26": (1.46, 3.05)}

        self.filtro18 = UWBFilter(logger=self.get_logger(), id_ancla="ID18")
        self.filtro22 = UWBFilter(logger=self.get_logger(), id_ancla="ID22")
        self.filtro26 = UWBFilter(logger=self.get_logger(), id_ancla="ID26")

        self.pattern = re.compile(r"ID18:\s*([0-9.]+)m\s+ID22:\s*([0-9.]+)m\s+ID26:\s*([0-9.]+)m")
        self.publisher_ = self.create_publisher(PoseWithCovarianceStamped, 'uwb/position', 10)

        try:
            self.ser = serial.Serial(self.get_parameter('puerto_com').value, 
                                     self.get_parameter('baudios').value, 
                                     timeout=0.01)
            self.get_logger().info("UWB Serial conectado y esperando IMU")
        except Exception as e:
            self.get_logger().error(f"Error serial: {e}")
            raise e

        self.timer = self.create_timer(0.01, self.serial_read_callback)

    def imu_callback(self, msg):
        q = msg.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)
        
        if not self.imu_ready:
            self.imu_ready = True

    def serial_read_callback(self):
        if not self.imu_ready or not self.ser.is_open:
            return

        while self.ser.in_waiting > 0:
            try:
                linea = self.ser.readline().decode('utf-8', errors='ignore').strip()
                match = self.pattern.search(linea)
                if match:
                    dists = [float(match.group(1)), float(match.group(2)), float(match.group(3))]
                    
                    d18_f = self.filtro18.update(dists[0])
                    d22_f = self.filtro22.update(dists[1])
                    d26_f = self.filtro26.update(dists[2])

                    h18 = abs(self.alturas_anclas["ID18"] - self.altura_tag)
                    h22 = abs(self.alturas_anclas["ID22"] - self.altura_tag)
                    h26 = abs(self.alturas_anclas["ID26"] - self.altura_tag)

                    d18_2d = corregir_altura(d18_f, h18)
                    d22_2d = corregir_altura(d22_f, h22)
                    d26_2d = corregir_altura(d26_f, h26)

                    if None in (d18_2d, d22_2d, d26_2d): continue

                    try:
                        arr = [Circle(*self.anchors["ID18"], d18_2d), 
                               Circle(*self.anchors["ID22"], d22_2d), 
                               Circle(*self.anchors["ID26"], d26_2d)]
                        result, _ = easy_least_squares(arr)
                        
                        x_tag = result.center.x
                        y_tag = result.center.y

                        # MATRIZ DE ROTACIÃ“N PARA EL OFFSET
                        # x_robot = x_tag - (dx * cos(yaw) - dy * sin(yaw))
                        # y_robot = y_tag - (dx * sin(yaw) + dy * cos(yaw))
                        
                        cos_th = math.cos(self.current_yaw)
                        sin_th = math.sin(self.current_yaw)
                        
                        x_robot = x_tag - (self.dx * cos_th - self.dy * sin_th)
                        y_robot = y_tag - (self.dx * sin_th + self.dy * cos_th)

                        msg = PoseWithCovarianceStamped()
                        msg.header.stamp = self.get_clock().now().to_msg()
                        msg.header.frame_id = "map"
                        msg.pose.pose.position.x = x_robot
                        msg.pose.pose.position.y = y_robot
                        msg.pose.pose.position.z = self.altura_tag
                        msg.pose.covariance[0] = 0.04
                        msg.pose.covariance[7] = 0.04
                        self.publisher_.publish(msg)

                    except Exception: pass
            except Exception: pass

def main(args=None):
    rclpy.init(args=args)
    node = UwbLocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()