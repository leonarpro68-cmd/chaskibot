# ChaskiBot

Bípedo de 12 servos (46 cm, 1.6 kg) que camina con una política de aprendizaje por refuerzo
entrenada en simulación y ejecutada a bordo en una Raspberry Pi 5.

Este repositorio contiene **el programa del robot y la política entrenada**. El diseño
mecánico (piezas, modelo 3D y modelo de simulación) **no se publica**.

## Videos

| Simulación: SismoBot, búsqueda y rescate con réplicas sísmicas | Robot real: ChaskiBot caminando |
|---|---|
| [![SismoBot en simulación](videos/sismobot_simulacion.gif)](videos/sismobot_simulacion.mp4) | [![ChaskiBot real](videos/chaskibot_robot_real.gif)](videos/chaskibot_robot_real.mp4) |
| [Ver video completo (1 min 12 s)](videos/sismobot_simulacion.mp4) | [Ver video completo (35 s)](videos/chaskibot_robot_real.mp4) |

## Qué hay aquí

| Carpeta | Contenido |
|---|---|
| `robot_real/a_bordo/` | Programa a bordo (`chaskibot.py`): lee la IMU y los 12 servos, corre la política a 50 Hz y manda las posiciones. Instrucciones en su `LEEME.md`. |
| `robot_real/mapa_articulaciones.json` | ID de cada servo → articulación, signo y límites de giro. |
| `politica/policy.onnx` | Política de marcha (47 observaciones → 12 posiciones). |

## Hardware

- 12 servos de bus serie: 6 Waveshare ST3215 (una pierna) y 6 Feetech STS3215-12V (la otra),
  a 1 Mbps por un adaptador USB.
- IMU BMI088 por I2C.
- Raspberry Pi 5 y un mando DualSense (por cable, Bluetooth o por wifi desde un PC).

## Cómo funciona la política

- **Entrada:** velocidad angular y gravedad estimadas por la IMU, el comando de velocidad del
  mando, posición y velocidad de las 12 articulaciones, la acción anterior y la fase del paso.
- **Salida:** la posición objetivo de cada servo, 50 veces por segundo.
- **Entrenamiento:** PPO en MuJoCo Warp ([mjlab](https://github.com/mujocolab/mjlab) /
  [unitree_rl_mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab)), con miles de robots
  en paralelo en una GPU. Para que funcione en el robot real se aleatoriza la fricción, las
  masas, los empujones y, sobre todo, **la respuesta de los servos de cada pierna por separado**
  (retraso de hasta 160 ms y rigidez variable), porque las dos piernas llevan servos distintos.
- **Recompensas** principales: seguir la velocidad pedida, levantar el pie al dar el paso, no
  irse de lado y mantener caderas y tobillos cerca de su postura (evita abrir las piernas
  cuando el robot se inclina).

## Seguridad a bordo

El programa apaga o detiene el robot si: el torso se inclina más de 45°, una cadera se abre
más de 30°, un servo no responde, la IMU se congela, la batería baja, el mando se desconecta
o se corta el wifi del mando (0.3 s sin datos → deja de caminar).

## Uso rápido

```bash
cd robot_real/a_bordo
python chaskibot.py --probar-bus          # comprobar los 12 servos
python chaskibot.py                        # con el mando conectado a la Pi
python chaskibot.py --mando-red            # mando por wifi; en el PC: python mando_red.py <ip-de-la-pi>
```

Mando: **X** pose, **R1** caminar, **Triángulo** volver a la pose, **O** parada, **PS** salir.
