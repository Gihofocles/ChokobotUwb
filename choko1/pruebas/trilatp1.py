import serial
import json
import numpy as np
import time
from collections import deque

# ==========================================
# 1. CONFIGURACION GENERAL
# ==========================================

ANCHORS_CONFIG = {
    0: (0.00, 0.00, 0.70),
    1: (0.92, 0.00, 1.50),
    2: (1.82, 0.00, 0.70),
    3: (1.79, 1.49, 1.49),
    4: (1.82, 2.94, 0.70), 
    5: (0.88, 2.94, 1.50),
    6: (0.00, 2.94, 0.70),
    7: (0.00, 1.46, 1.50)
}

# --- LISTA NEGRA DE ANCLAS ---
ANCLAS_IGNORADAS = ["A2","A4","A5","A8"]

SERIAL_PORT = '/dev/ttyAMA0'
BAUD_RATE = 115200
INTERVALO_IMPRESION = 2.0 

# Parametros de Filtros
V = 5                              # Ventana para la media móvil de las anclas
VENTANA_MEDIA_MOVIL_POSICION = 15  
LIMITE_DISTANCIA = 4.0     

# ==========================================
# 2. FILTROS
# ==========================================

class FiltroMediaMovilAnclas:
    def __init__(self, ventana):
        self.historial = deque(maxlen=ventana)

    def filtrar(self, dist):
        # Descartar valores fuera de rango o errores (-1.0)
        if dist <= 0.1 or dist > LIMITE_DISTANCIA:
            return None
            
        self.historial.append(dist)
        
        # Esperar a tener al menos un par de datos para promediar
        if len(self.historial) < 2:
            return None
            
        # Retorna el promedio aritmético (Media Móvil) de la ventana V
        return np.mean(self.historial)

class FiltroPosicion:
    def __init__(self, ventana):
        self.historial = deque(maxlen=ventana)

    def filtrar(self, pos):
        self.historial.append(pos)
        return np.mean(self.historial, axis=0)

# ==========================================
# 3. SOLUCIONADOR
# ==========================================

class SolucionadorUWB:
    def __init__(self, anchors):
        self.anchor_positions = np.array([anchors[i] for i in range(len(anchors))])
        self.num_anchors = len(anchors)

    def calcular_posicion(self, distancias_dict):
        A = []
        b = []
        indices_validos = []
        dists_validas = []
        
        for i in range(self.num_anchors):
            key = f"A{i+1}"
            if key in distancias_dict and distancias_dict[key] is not None:
                indices_validos.append(i)
                dists_validas.append(distancias_dict[key])

        # Bajamos el límite a 2 para forzar a la matriz a resolver con lo que tiene
        if len(indices_validos) < 2:
            return None

        ref_idx = indices_validos[-1]
        x_ref, y_ref, z_ref = self.anchor_positions[ref_idx]
        d_ref = dists_validas[-1]

        for j in range(len(indices_validos) - 1):
            idx = indices_validos[j]
            x_i, y_i, z_i = self.anchor_positions[idx]
            d_i = dists_validas[j]
            
            A.append([2 * (x_i - x_ref), 2 * (y_i - y_ref), 2 * (z_i - z_ref)])
            val = (x_i**2 + y_i**2 + z_i**2 - d_i**2) - (x_ref**2 + y_ref**2 + z_ref**2 - d_ref**2)
            b.append(val)

        try:
            pos_estimada, _, _, _ = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)
            return pos_estimada
        except:
            return None

# ==========================================
# 4. IMPRESION EN PANTALLA
# ==========================================

def imprimir_estado(tiempo, pos_filtrada, dist_limpias, json_crudo):
    print("\n" + "="*70)
    print(f"TIEMPO: {tiempo} | ANCLAS ACTIVAS: {len(dist_limpias)}")
    print(f"JSON CRUDO: {json_crudo}") 
    print("-" * 70)
    
    linea = "DISTANCIAS FILTRADAS (m): "
    for k in sorted(dist_limpias.keys()):
        linea += f"[{k}]: {dist_limpias[k]:.2f}  "
    print(linea)

    # Ahora siempre imprimimos la posición usando los datos disponibles o retenidos
    print(f">> POSICION XYZ: X={pos_filtrada[0]:.3f}, Y={pos_filtrada[1]:.3f}, Z={pos_filtrada[2]:.3f}")
    print("="*70)

# ==========================================
# 5. MAIN
# ==========================================

def main():
    solucionador = SolucionadorUWB(ANCHORS_CONFIG)
    filtros_anclas = {f"A{i+1}": FiltroMediaMovilAnclas(V) for i in range(8)}
    filtro_posicion = FiltroPosicion(VENTANA_MEDIA_MOVIL_POSICION)
    
    ultimo_tiempo = 0
    # Inicializamos una coordenada de arranque por si falla desde el inicio
    ultima_pos = np.array([0.0, 0.0, 0.0]) 
    
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        ser.reset_input_buffer()
        print(f"--- Sistema Iniciado | Ignorando: {ANCLAS_IGNORADAS} ---")
    except Exception as e:
        print(f"Error Serial: {e}")
        return

    try:
        while True:
            if ser.in_waiting > 0:
                linea = ser.readline().decode('utf-8', errors='replace').strip()
                
                try:
                    datos = json.loads(linea)
                    tiempo_actual = time.time()
                    dist_limpias = {}

                    # 1. Aplicar Filtro solo a las anclas que NO están ignoradas
                    for key in filtros_anclas:
                        if key in datos and key not in ANCLAS_IGNORADAS:
                            d_filtrada = filtros_anclas[key].filtrar(datos[key])
                            if d_filtrada is not None:
                                dist_limpias[key] = d_filtrada

                    # 2. Calcular posicion
                    pos_cruda = solucionador.calcular_posicion(dist_limpias)
                    
                    # 3. Suavizado de posición final y retención de memoria
                    if pos_cruda is not None:
                        pos_final = filtro_posicion.filtrar(pos_cruda)
                        ultima_pos = pos_final # Guardamos el último dato bueno
                    else:
                        pos_final = ultima_pos # Usamos el dato anterior si el cálculo colapsa

                    # 4. Imprimir
                    if (tiempo_actual - ultimo_tiempo) >= INTERVALO_IMPRESION:
                        imprimir_estado(time.strftime('%H:%M:%S'), pos_final, dist_limpias, linea)
                        ultimo_tiempo = tiempo_actual
                        ser.reset_input_buffer()

                except json.JSONDecodeError:
                    continue
    except KeyboardInterrupt:
        print("\nCerrando programa...")
    finally:
        if 'ser' in locals() and ser.is_open:
            ser.close()

if __name__ == "__main__":
    main()