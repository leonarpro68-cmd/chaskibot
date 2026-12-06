# ChaskiBot a bordo (Raspberry Pi 5)

Corre `policy.onnx` a 50 Hz en el robot real. En cada ciclo lee los 12 STS3215 con un solo
SYNC_READ y la IMU BMI088 por I2C, arma las 47 observaciones como en mjlab y manda los 12
objetivos con un SYNC_WRITE.

| Archivo | Qué hace |
|---|---|
| `chaskibot.py` | Programa principal: estados, seguridad, mando y bucle de 50 Hz |
| `bus_sts.py` | Protocolo de los servos (SYNC_READ/SYNC_WRITE; si falla, lecturas sueltas) |
| `imu_bmi088.py` | Driver del BMI088 y filtro de gravedad (hilo a 400 Hz) |
| `politica.py` | ONNX, observaciones y conversión pasos ↔ radianes con `../mapa_articulaciones.json` |
| `mando.py` | DualSense por evdev |
| `mando_red.py` | Mando por wifi: el PC lee el DualSense y lo manda a la Pi (`chaskibot.py --mando-red`) |
| `calibrar_mando.py` | Mide los ejes del mando y los guarda en `config_pi.json` |
| `analizar_registro.py` | Resume un registro de marcha (`registros/*.npz`) |
| `config_pi.json` | Puerto, ejes de la IMU, velocidades máximas y límites de seguridad |
| `probar_bus_falso.py` | **PC o Pi**: prueba el protocolo con un puerto serie falso |

## Instalación en la Pi (Raspberry Pi OS Bookworm, 64 bits)

```bash
sudo raspi-config nonint do_i2c 0                      # activa I2C
echo 'dtparam=i2c_arm_baudrate=400000' | sudo tee -a /boot/firmware/config.txt
sudo usermod -aG dialout,i2c,input $USER               # puerto serie, I2C y mando sin sudo
sudo reboot

git clone <este repo> && cd <carpeta del repo>/robot_real/a_bordo
python3 -m venv ~/venv-chaski && source ~/venv-chaski/bin/activate
pip install numpy onnxruntime pyserial smbus2 evdev
```

**IMU YBX-BMI088 → Pi:** VCC a 3.3 V (pin 1), GND (pin 6), SDA a GPIO2 (pin 3), SCL a GPIO3
(pin 5). `i2cdetect -y 1` debe mostrar 0x18 o 0x19 (acelerómetro) y 0x68 o 0x69
(giroscopio). El programa prueba las dos direcciones de cada uno.

**Bus de servos:** la placa USB aparece como `/dev/ttyACM0` (CH343). Si sale otro nombre,
cámbialo en `config_pi.json` o usa `--puerto`.

## Puesta en marcha, en este orden

1. **`python chaskibot.py --probar-bus`**: deben responder los 12, a 12 V y con P = 32 (el
   modelo lo supone). En postura erguida, todas las articulaciones deben marcar cerca de
   0 rad. También mide cuánto tarda la lectura de los 12; tiene que quedar muy por debajo
   de 20 ms.
2. **`python chaskibot.py --probar-imu`**: con el robot en la mano, comprueba los signos que
   muestra en pantalla. Recuerda que en el marco del modelo **x apunta hacia ATRÁS** del
   robot e **y hacia su DERECHA**. Corrige `ejes_imu` en `config_pi.json` hasta que todo
   cuadre y pon `"imu_calibrada": true`. Sin eso el programa no deja caminar.
   - Ejemplo: si el chip va con su +x hacia adelante y su +y hacia la izquierda del robot,
     queda `{"x": "-x", "y": "-y", "z": "+z"}`.
3. **`python chaskibot.py --probar-mando`**: stick izquierdo arriba = adelante +. Si sale al
   revés, añade `--invertir-avance` a los demás comandos.
4. **`python chaskibot.py --simular`**: hace todo menos escribir en los servos. Sirve para
   comprobar el ciclo (máx. < 20 ms, 0 atrasos) y ver las observaciones con el robot en la
   mano.
5. **Colgado**: `python chaskibot.py`, después X (pose inicial) y R1 (caminar). Mueve el
   stick y las piernas deberían dar pasos en el aire. Alternativa sin mando:
   `python chaskibot.py --sin-mando --comando 0.5 0 0 --duracion 10`.
6. **Con soporte** (arnés o cuerda floja) → **libre**. La rapidez empieza al 50 % y la
   cruceta arriba/abajo la sube o la baja.

## Mando

| Botón | Acción |
|---|---|
| X | Activa el torque y lleva el robot en 3 s a la pose inicial (agachado) |
| R1 | Caminar (la política toma el control) |
| Triángulo | Deja de caminar y vuelve a la pose inicial en 1 s |
| **O** | **PARADA**: torque apagado en los 12 |
| Cruceta ↑/↓ | Rapidez máxima 25-100 % |
| PS | Salir |
| Stick izq. / stick der. X | Adelante-atrás y lateral / giro |

## Paradas automáticas (torque apagado)

- El torso pasa de 45° de inclinación (`inclinacion_max_grados`).
- Un servo da error de temperatura, corriente o sobrecarga.
- Faltan servos en 3 ciclos seguidos (60 ms).
- La IMU lleva más de 100 ms sin datos.
- El voltaje baja de 10.5 V durante 0.5 s.
- Se desconecta el mando mientras camina.
- Ctrl+C o cualquier excepción.

Cada marcha se guarda en `registros/marcha_*.npz`, con observaciones, acciones, pasos
pedidos y medidos, y voltaje. Sirve para comparar el robot con la simulación.

## Lo que ya está verificado (en el PC, 2026-11-29)

- **En simulación (MuJoCo, con el modelo del robot, que no se incluye en este repo):** el
  mismo controlador camina como en el entrenamiento: adelante 0.35 → 88 %, atrás 0.20 → 84 %,
  lateral 0.15 → 70 %, giro 0.8 → 101 %. La gravedad estimada se desvía unos 1.5° de la real.
- **Seguridad, en simulación:** Triángulo vuelve a la pose, O para, un empujón que lo tira
  activa la parada por caída, un servo mudo provoca la parada, y sin IMU calibrada no
  camina.
- **`probar_bus_falso.py`**: protocolo con y sin eco, signo de velocidad y carga, y bytes
  0xFF 0xFF dentro de los datos.

## Sin verificar en hardware

- El SYNC_READ en estos servos. Si falla, el programa cae solo a lecturas individuales y lo
  avisa.
- Que velocidad objetivo 0 signifique "máxima" (es lo que dice el mapa de Feetech). Si en
  la prueba colgado las piernas no se mueven, cambia `velocidad_servo` en
  `config_pi.json` a 3400.
- La orientación de la IMU en el robot (paso 2).
- La prioridad de tiempo real necesita root. Sin ella el programa corre igual, pero
  conviene mirar los atrasos.
