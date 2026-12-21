import serial
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import collections

# --- CONFIGURACIÓN DEL PUERTO SERIE ---
PUERTO = 'COM20'
BAUDIOS = 9600
PUNTOS_MAXIMOS = 100  

try:
    puerto_serie = serial.Serial(PUERTO, BAUDIOS, timeout=0.1)
    print(f"Conectado a {PUERTO} a {BAUDIOS} baudios.")
except Exception as e:
    print(f"Error al conectar con {PUERTO}: {e}")
    exit()

# --- VECTORES DE DATOS ---
datos_sp = collections.deque([0] * PUNTOS_MAXIMOS, maxlen=PUNTOS_MAXIMOS)
datos_pv = collections.deque([0] * PUNTOS_MAXIMOS, maxlen=PUNTOS_MAXIMOS)
datos_pwm = collections.deque([0] * PUNTOS_MAXIMOS, maxlen=PUNTOS_MAXIMOS)
datos_error = collections.deque([0] * PUNTOS_MAXIMOS, maxlen=PUNTOS_MAXIMOS)

# --- CONFIGURACIÓN DE LA FIGURA ---
fig = plt.figure(figsize=(10, 8))
fig.canvas.manager.set_window_title('Monitoreo de Control PID - Suspension')

# Subplot 1: Velocidad (SP vs PV)
ax1 = fig.add_subplot(3, 1, 1)
linea_sp, = ax1.plot(datos_sp, label='Set Point (SP)', color='blue', linestyle='--')
linea_pv, = ax1.plot(datos_pv, label='Velocidad Real (PV)', color='red')
ax1.set_ylabel('Velocidad (RPM)')
ax1.set_title('Respuesta del Sistema PID')
ax1.legend(loc='upper right')
ax1.grid(True)

# Subplot 2: PWM
ax2 = fig.add_subplot(3, 1, 2)
linea_pwm, = ax2.plot(datos_pwm, label='Señal de Control (PWM)', color='green')
ax2.set_ylabel('PWM (0-255)')
ax2.set_ylim(-10, 265)
ax2.legend(loc='upper right')
ax2.grid(True)

# Subplot 3: Error
ax3 = fig.add_subplot(3, 1, 3)
linea_error, = ax3.plot(datos_error, label='Error (SP - PV)', color='purple')
ax3.set_ylabel('Error (RPM)')
ax3.set_xlabel('Muestras')
ax3.legend(loc='upper right')
ax3.grid(True)

def actualizar_grafica(frame):
    try:
        while puerto_serie.in_waiting > 0:
            linea = puerto_serie.readline().decode('utf-8').strip()
            
            # Verificamos qué llega en la consola de Python para diagnosticar
            # print(f"Recibido: {linea}") 
            
            valores = linea.split(',')
            
            if len(valores) == 4:
                # Extraemos el número después de los dos puntos ":"
                pwm_val = float(valores[0].split(':')[1])
                pv_val = float(valores[1].split(':')[1])
                error_val = float(valores[2].split(':')[1])
                
                # Calculamos el SP = PV + Error
                sp_val = pv_val + error_val
                
                datos_sp.append(sp_val)
                datos_pv.append(pv_val)
                datos_pwm.append(pwm_val)
                datos_error.append(error_val)
                
        linea_sp.set_ydata(datos_sp)
        linea_pv.set_ydata(datos_pv)
        linea_pwm.set_ydata(datos_pwm)
        linea_error.set_ydata(datos_error)
        
        ax1.set_ylim(min(min(datos_sp), min(datos_pv)) - 20, max(max(datos_sp), max(datos_pv)) + 20)
        ax3.set_ylim(min(datos_error) - 10, max(datos_error) + 10)
        
    except ValueError as e:
        print(f"Error convirtiendo a número. Datos recibidos: {linea}")
    except IndexError:
        print(f"Formato incorrecto. Faltan los dos puntos ':'. Datos recibidos: {linea}")
    except Exception as e:
        pass 

    return linea_sp, linea_pv, linea_pwm, linea_error

ani = animation.FuncAnimation(fig, actualizar_grafica, interval=50, blit=False, cache_frame_data=False)

plt.tight_layout()
plt.show()

puerto_serie.close()
