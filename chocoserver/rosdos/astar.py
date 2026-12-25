#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import json
import time

class AStarSequencer(Node):
    def __init__(self):
        # Se inicializa el nodo
        super().__init__('astar_sequencer')
        
        # --- ESTADO INICIAL ---
        self.lines = []
        self.target = 'both' # Por defecto envía a ambos si el JSON no lo especifica
        self.current_index = 0
        self.is_active = False
        self.robots = {}
        
        # Nuevo estado para saber exactamente qué confirmación buscamos
        self.waiting_for = None # Puede ser 'READYCHECK', 'DONE', o 'DELAY'

        # --- PARÁMETROS DE CONTROL ---
        self.last_send_time = 0.0
        self.config_delay = 0.6  # Delay para comandos veloces como 'V' o 'RESET'
        self.timeout = 8.0       # Tiempo máximo de espera (sólo para DONE)

        # --- COMUNICACIONES ---
        self.mission_sub = self.create_subscription(
            String, 
            '/choko/mission', 
            self.mission_callback, 
            10
        )

        self.pubs = {}
        self.subs = {} 

        self.control_timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("🚀 Secuenciador Central listo. Escuchando misiones en /choko/mission")

    def mission_callback(self, msg):
        """Procesa el JSON y decide a qué robot(s) enviar la secuencia"""
        try:
            data = json.loads(msg.data)
            
            # Limpiamos el texto: minúsculas y sin espacios
            raw_target = str(data.get("robot", "both")).lower().replace(" ", "")
            self.target = raw_target
            
            self.lines = data.get("instructions", [])
            
            if not self.lines:
                self.get_logger().warn("Recibido JSON sin instrucciones.")
                return

            # Configurar publicadores y estados según el target
            self.setup_robots()
            
            # Reiniciar índices
            self.current_index = 0
            self.is_active = True
            self.waiting_for = None
            self.get_logger().info(f"✅ Nueva misión para: {list(self.robots.keys())}. {len(self.lines)} pasos.")
            
        except json.JSONDecodeError:
            self.get_logger().error("Error: El mensaje recibido no es un JSON válido.")

    def setup_robots(self):
        """Crea dinámicamente publicadores y suscriptores para los robots especificados"""
        self.robots = {}
        target_ids = []
        
        # Lógica robusta para detectar los robots a controlar
        if self.target in ['both', 'ambos', 'todos']:
            target_ids = ['robot1', 'robot2']
        elif '1' in self.target and '2' in self.target:
            target_ids = ['robot1', 'robot2']
        elif '1' in self.target:
            target_ids = ['robot1']
        elif '2' in self.target:
            target_ids = ['robot2']
        else:
            # Fallback por seguridad, se asume 'both'
            target_ids = ['robot1', 'robot2']

        for r_id in target_ids:
            # Estado inicial de cada robot
            self.robots[r_id] = {'ready': True}
            
            # Crear publicador si no existe
            if r_id not in self.pubs:
                pub_topic = f'/{r_id}/choko/instructions'
                sub_topic = f'/{r_id}/choko/serial'
                
                self.pubs[r_id] = self.create_publisher(String, pub_topic, 10)
                
                # Guardamos la suscripción escuchando el serial del robot específico
                self.subs[r_id] = self.create_subscription(
                    String, 
                    sub_topic, 
                    self.make_callback(r_id), 
                    10
                )
                self.get_logger().info(f"📡 Canales configurados para {r_id}")

    def make_callback(self, robot_id):
        """Maneja el feedback DONE y READYCHECK de cada robot individualmente"""
        def callback(msg):
            if not self.is_active:
                return
                
            data = msg.data.strip().upper()
            is_valid_signal = False
            
            # 🛑 LA BARRERA: Solo procesamos la señal si es exactamente lo que estamos esperando
            if self.waiting_for == 'READYCHECK' and "READYCHECK" in data:
                is_valid_signal = True
            elif self.waiting_for == 'DONE' and "DONE" in data:
                is_valid_signal = True
            
            if is_valid_signal:
                if robot_id in self.robots and not self.robots[robot_id]['ready']:
                    self.get_logger().info(f"✅ {robot_id.upper()} confirmó {self.waiting_for} (Paso {self.current_index}/{len(self.lines)})")
                    self.robots[robot_id]['ready'] = True
                    
        return callback

    def control_loop(self):
        """Envía el siguiente comando cuando TODOS los robots objetivo están listos"""
        if not self.is_active or not self.robots:
            return

        if self.current_index >= len(self.lines):
            self.get_logger().info("🏁 Misión finalizada con éxito.")
            self.is_active = False
            return

        ahora = time.time()
        
        # Sincronización crucial: all_ready solo será True cuando AMBOS respondan
        all_ready = all(r['ready'] for r in self.robots.values())

        # Gestión de Timeouts y Delays (Solo si aún no están listos)
        if not all_ready:
            elapsed = ahora - self.last_send_time
            
            if self.waiting_for == 'DELAY' and elapsed >= self.config_delay:
                # Comandos de configuración avanzan por delay
                for r in self.robots.values(): r['ready'] = True
                
            elif self.waiting_for == 'DONE' and elapsed >= self.timeout:
                # Los comandos de movimiento conservan su timeout normal
                for r_id, r_info in self.robots.items():
                    if not r_info['ready']:
                        self.get_logger().warn(f"⚠️ {r_id.upper()} Timeout esperando DONE. Forzando listo...")
                        r_info['ready'] = True
                        
            elif self.waiting_for == 'READYCHECK':
                # BARRERA ESTRICTA: No hacemos nada. Ignoramos el timeout. 
                # Esperamos aquí infinitamente hasta que el callback reciba ambos READYCHECK.
                pass 

        # Volvemos a calcular por si el bloque anterior forzó algún ready
        all_ready = all(r['ready'] for r in self.robots.values())

        # Envío simultáneo
        if all_ready and self.is_active:
            comando = self.lines[self.current_index]
            
            # Identificamos qué vamos a esperar para este comando
            if comando.upper() == "READY":
                self.waiting_for = 'READYCHECK'
            elif comando.upper().startswith('V') or comando.upper() == "RESET":
                self.waiting_for = 'DELAY'
            else:
                self.waiting_for = 'DONE'
            
            msg = String(data=comando)
            
            # Publicación simultánea a los topics de ambos robots
            for r_id in self.robots.keys():
                self.pubs[r_id].publish(msg)
                self.robots[r_id]['ready'] = False # Bloqueamos ambos hasta recibir confirmación
            
            self.last_send_time = ahora
            self.get_logger().info(f"🚀 [Paso {self.current_index+1}] Enviando a {list(self.robots.keys())}: {comando} (Esperando: {self.waiting_for})")
            self.current_index += 1

def main():
    rclpy.init()
    node = AStarSequencer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()