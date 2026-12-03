# Probar la IMU (MPU6050) en el robot

Rama: `feature/firmware/imu`. Código: `firmware/micro_ros/drivers/mpu6050/` (el chip),
`firmware/micro_ros/logica/imu.c` (ángulo, calibración, deriva) y `main/main.c` (topics).
Opciones: `idf.py menuconfig` → *Prometeo - IMU MPU6050 (chip)* y *Prometeo - IMU (angulo)*.

## 0. Antes de empezar (una vez por compu)

1. micro-ROS reconstruido con 8 publishers / 8 suscripciones: ver `RECONSTRUIR_MICROROS.md`.
2. Servo 1 (cámara) en `-1` en menuconfig (ver el final de `RECONSTRUIR_MICROROS.md`).
3. Chequear pines, desde la raíz del repo: `python3 firmware/scripts/check_pins.py` → sin `ERROR`.

## 1. Sin la IMU conectada (se puede probar ya)

El robot tiene que andar igual que antes, solo que sin ángulo.

```bash
cd firmware/micro_ros
idf.py -p /dev/ttyUSB0 flash monitor
```

En el monitor:

```
E (...) mpu6050: no contesta en 0x68 (SDA=0, SCL=15): revisar cables
E (...) imu: Sin IMU: el robot sigue, pero sin angulo (...)
```

Con el agente conectado, en otra terminal:

```bash
ros2 topic echo /prometeo/imu/estado
# {"estado":"SIN_IMU","deriva_dps":null,"mediciones":0,"segundos":0,"error_estimado":null}

ros2 topic list | grep imu        # /prometeo/imu/angulo existe, pero no publica nada
```

Comprobar que lo de siempre sigue andando: `/prometeo/distancias`, `/prometeo/velocidad_ruedas`,
mover el robot desde el panel, el brazo, `/prometeo/servos/estado`.

## 2. Conexión

| GY-521 | ESP32 |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO0 |
| SCL | GPIO15 |
| AD0 | sin conectar o a GND (dirección 0x68) |

GPIO0 es un pin de arranque: si la placa no arranca o entra sola en modo de grabación con la IMU
conectada, avisar (las resistencias de la GY-521 deberían dejarlo en alto).

## 3. Arranque y calibración

Prender con el robot **quieto** (apoyado, motores parados). En el monitor:

```
I (...) mpu6050: WHO_AM_I = 0x68 (OK)
I (...) imu: Calibrando: hace falta el robot quieto 400 lecturas seguidas
I (...) imu: Calibrada: gravedad 1.0xx g, arriba = (x, y, z), error giro = (a, b, c) grados/s
```

- `gravedad` tiene que dar cerca de 1 (entre 0,9 y 1,1).
- `arriba`: con la IMU plana debería ser ~`(0.00, 0.00, 1.00)`, o `-1.00` si está boca abajo. Si está
  inclinada se reparte entre ejes: está bien, el firmware lo compensa solo.
- `error giro`: cualquier valor chico (hasta algunos grados/s) es normal, es lo que se resta.

```bash
ros2 topic echo /prometeo/imu/estado       # "estado":"LISTA"
ros2 topic echo /prometeo/imu/angulo --qos-reliability best_effort
```

`imu/angulo` es *best effort*: sin `--qos-reliability best_effort` el `echo` no muestra nada.

## 4. Pruebas

| # | Qué hacer | Qué tiene que pasar |
|---|---|---|
| 4.1 | Prender y **mover el robot con la mano** mientras calibra | `Se esta moviendo: calibro cuando quede quieto`. Al dejarlo quieto, a los 2 s calibra |
| 4.2 | Girar el robot a mano **a la izquierda** (visto desde arriba) | El ángulo **sube** (positivo) |
| 4.3 | Girarlo 90° contra una escuadra o la pared | El ángulo cambia ~90 (anotar cuánto da) |
| 4.4 | Girarlo una vuelta entera y volver al lugar | Vuelve cerca del valor inicial (pasa por 180 → -180) |
| 4.5 | Girar desde el panel a máxima velocidad | El ángulo sigue al robot. Si aparece `Saturada` en el monitor, avisar |
| 4.6 | `ros2 topic pub --once /prometeo/imu/poner_cero std_msgs/msg/Empty {}` | El ángulo pasa a 0 (`Angulo en 0` en el monitor) |
| 4.7 | `ros2 topic pub --once /prometeo/imu/calibrar std_msgs/msg/Empty {}` con el robot quieto | `Calibrada: ...` a los ~2 s. **El ángulo no cambia** |
| 4.8 | Lo mismo que 4.7, pero con el robot andando | No calibra mientras anda; calibra cuando para 2 s. El ángulo nunca se corta |
| 4.9 | Desconectar el cable SDA con el robot prendido | `Se perdio la IMU`, estado `PERDIDA`, deja de publicar el ángulo |
| 4.10 | Volver a conectarlo | `Volvio la IMU: el angulo puede tener error`, estado `LISTA` |
| 4.11 | Mandar el robot a andar y frenarlo varias veces | En cada parada de más de ~0,7 s: `Deriva: ... grados/s` en el monitor y en `imu/estado` |

## 5. Prueba de deriva (para decidir si hace falta recalibrar durante la partida)

1. Prender el robot y dejarlo **quieto 5 minutos**, sin tocarlo.
2. Anotar el ángulo al principio y al final, y la `deriva_dps` de `imu/estado`.
3. Repetir **recién prendido** (en frío) y **después de 10 minutos prendido** (en caliente).

| Resultado en 5 min | Qué significa |
|---|---|
| Menos de ~3° | Alcanza con calibrar al prender + que el mover se enderece con las paredes |
| Decenas de grados | Hace falta la mejora "recalibrar sola en las paradas" (anotada en `logica/imu.h`) |

Si en frío deriva mucho y en caliente poco: prender el robot unos minutos antes de calibrar y largar.

## 6. Si algo no anda

| Síntoma | Qué revisar |
|---|---|
| `no contesta en 0x68` | Cables, 3.3 V, que SDA/SCL no estén cruzados. Si AD0 está en alto, la dirección es 0x69 (menuconfig) |
| `WHO_AM_I = 0x.., esperaba 0x68` | Es una copia del chip (contesta otro número). Pasar el número para ver si es compatible |
| Nunca termina de calibrar (`Se esta moviendo` sin parar) | Vibración (¿motores?). Subir *Variacion maxima ... quieto* en menuconfig |
| `La gravedad dio ... g` | IMU mal soldada o rango del acelerómetro mal elegido |
| El ángulo baja al girar a la izquierda | Avisar: el signo de "arriba" está al revés |
| 90° reales dan bastante distinto de 90 | Anotar cuánto da y avisar (puede ser el rango del giroscopio o la frecuencia) |
| `Saturada` al girar rápido | Subir el rango del giroscopio a ±2000 en menuconfig |
| La placa no arranca con la IMU conectada | GPIO0 en bajo al prender: revisar la GY-521 |
