import serial
import threading
import time
import sys

# --- CONFIGURACIÓN ---
PUERTO = '/dev/ttyUSB0'
BAUD_RATE = 230400 
# ---------------------

def leer_desde_esp(ser):
    """Función que se ejecutará en segundo plano leyendo datos del ESP"""
    while True:
        try:
            if ser.in_waiting > 0:
                linea = ser.readline().decode('utf-8', errors='replace').rstrip()
                print(f"\r[ESP] {linea}")
                # Imprime de nuevo el prompt para escribir, para que no se vea feo en consola
                print("Comando: ", end="", flush=True) 
        except serial.SerialException:
            # Si se desconecta, salimos del hilo silenciosamente
            break

try:
    ser = serial.Serial(PUERTO, BAUD_RATE, timeout=1)
    ser.reset_input_buffer()
    print(f"Conectado a {PUERTO} a {BAUD_RATE} baudios.")
    print("Escribe un comando y presiona ENTER para enviarlo.")
    print("Escribe 'SALIR' para terminar el programa.\n")
    print("-" * 50)

    # Creamos e iniciamos el hilo que lee los datos
    hilo_lectura = threading.Thread(target=leer_desde_esp, args=(ser,), daemon=True)
    hilo_lectura.start()

    # Bucle principal para enviar datos
    while True:
        # Esperamos a que el usuario escriba algo
        comando = input("Comando: ")
        
        if comando.upper() == 'SALIR':
            break
        
        if comando != "":
            # IMPORTANTE: Agergamos '\n' al final porque el ESP suele necesitar 
            # un salto de línea para saber que el comando terminó.
            # Luego convertimos el texto a bytes (.encode) para poder enviarlo por serie.
            comando_con_salto = comando + '\n'
            ser.write(comando_con_salto.encode('utf-8'))

except serial.SerialException as e:
    print(f"\n[ERROR] No se pudo abrir el puerto {PUERTO}.")
    print(f"Detalles: {e}")
except KeyboardInterrupt:
    print("\n\nPrograma detenido por el usuario.")
finally:
    if 'ser' in locals() and ser.is_open:
        ser.close()
        print("Puerto serie cerrado correctamente.")