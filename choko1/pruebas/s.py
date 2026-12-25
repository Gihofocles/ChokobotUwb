from gpiozero import AngularServo
from gpiozero.pins.pigpio import PiGPIOFactory
import time
import sys

class ServoController:
    def __init__(self):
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
        
        print('Servicio iniciado. Servo en posición de ABRIR por defecto (65°).')

    def procesar_comando(self, comando):
        comando = comando.strip().lower()
        if comando == "cerrar":
            self.mover_a(92)
        elif comando == "abrir":
            self.mover_a(65)
        else:
            print("Comando no reconocido. Por favor ingresa 'abrir' o 'cerrar'.")

    def mover_a(self, angulo):
        print(f'Moviendo a {angulo}°...')
        self.servo.angle = angulo
        time.sleep(0.5)
        self.servo.detach()

def main():
    try:
        node = ServoController()
    except Exception as e:
        print(f"Error al inicializar el hardware: {e}")
        sys.exit(1)

    print("\n--- Consola de Prueba del Servo ---")
    print("Escribe 'abrir' para ir a 65°")
    print("Escribe 'cerrar' para ir a 92°")
    print("Escribe 'salir' para terminar")
    print("-----------------------------------\n")

    try:
        while True:
            comando = input("Comando: ")
            if comando.strip().lower() == 'salir':
                print("Finalizando prueba...")
                break
            
            node.procesar_comando(comando)
            
    except KeyboardInterrupt:
        print("\nPrueba interrumpida por el usuario (Ctrl+C).")

if __name__ == '__main__':
    main()