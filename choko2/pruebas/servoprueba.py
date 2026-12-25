from gpiozero import AngularServo
from gpiozero.pins.pigpio import PiGPIOFactory
from time import sleep

# --- CONFIGURACIÓN ---
# Usamos pigpio para evitar vibraciones
factory = PiGPIOFactory()

# Ajusta min_pulse_width y max_pulse_width según tu servo específico
servo = AngularServo(18, 
                    min_angle=0, 
                    max_angle=180, 
                    min_pulse_width=0.0005, 
                    max_pulse_width=0.0025, 
                    pin_factory=factory)

def mover_a_posicion(angulo, tiempo_espera=0.5):
    """
    Mueve el servo a un ángulo específico y luego libera el pin 
    para evitar calentamiento o zumbidos.
    """
    print(f"Moviendo a {angulo}°...")
    servo.angle = angulo
    sleep(tiempo_espera) # Tiempo para que el brazo llegue físicamente
    servo.detach()       # "Apaga" la señal para silencio total

def ciclo_automatico(angulo_a, angulo_b, repeticiones=None):
    """
    Alterna entre dos ángulos. Si repeticiones es None, es infinito.
    """
    contador = 0
    try:
        while repeticiones is None or contador < repeticiones:
            mover_a_posicion(angulo_a)
            sleep(1) # Pausa entre movimientos
            
            mover_a_posicion(angulo_b)
            sleep(1)
            
            if repeticiones:
                contador += 1
    except KeyboardInterrupt:
        print("\nCiclo detenido por el usuario.")

# --- EJECUCIÓN ---
if __name__ == "__main__":
    # Aquí es donde automatizas: 65 y 90 grados
    # Puedes cambiar los números o el tiempo de espera fácilmente
    print("Iniciando secuencia automática (Ctrl+C para detener)...")
    ciclo_automatico(65, 92)