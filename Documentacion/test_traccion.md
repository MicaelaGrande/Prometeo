# Test de traccion (sintonia del lazo de rpm y rumbo)

Firmware `firmware/micro_ros/main/main_test_traccion.c`: `/cmd_vel` mueve el robot igual que el
firmware normal (traccion -> lazo de rpm), pero **sin** sensores, freno de emergencia, centrado ni
servos. Publica lo que hace falta para sintonizar el lazo en el piso y compara el rumbo de los
encoders con el de la IMU. Las ganancias se cambian en caliente, sin recompilar.

## Compilar

`menuconfig` -> *Prometeo - Test de traccion* -> activar `PROMETEO_BUILD_TRACCION_TEST`
(desactivar antes *Test de motores*). Compilar **sin** `PROMETEO_MINIMAL` (usa `logica/`):

```bash
distrobox enter jazzyDesktop -- bash -lc ". ~/.espressif/tools/activate_idf_v5.5.4.sh; \
  cd /run/host/run/media/storage1/06-ROS2/prometeo/firmware/micro_ros && idf.py build flash monitor"
```

## Topics (namespace `/prometeo`, nodo `traccion_test`)

| Topic | Tipo | Contenido |
|---|---|---|
| `cmd_vel` (sub, best effort) | Twist | `linear.x` m/s, `angular.z` rad/s. Failsafe: frena si no llega nada en 300 ms |
| `traccion_test/ruedas` (best effort) | Float32MultiArray | `[rpm pedida A..D, rpm medida A..D (con signo), duty A..D, rpm cruda A..D]` |
| `traccion_test/pid` (best effort) | Float32MultiArray | `[objetivo con rampa, P, I, D, FF, sincronia]` x A..D |
| `traccion_test/rumbo` (best effort) | Float32MultiArray | `[rumbo encoders °, rumbo IMU ° (NaN si no esta lista), giro acumulado encoders °, v m/s, w rad/s, estado IMU]` |
| `traccion_test/estado` | String (JSON) | estado, alarma, modo del lazo, cmd_vel recibidos, IMU |
| `traccion_test/pid/actual` | Float32MultiArray | ganancias en uso: `[kp, ki, kd, kff, kp_w, ki_w, corr_izq, corr_der, proteccion, id de arranque]` |
| `traccion_test/pid/set` (sub) | Float32MultiArray | mismo orden; `NaN` = no cambiar |
| `traccion_test/rumbo_cero` (sub) | Empty | rumbo de encoders e IMU a 0 |
| `imu/calibrar`, `motores/liberar` (sub) | Empty | igual que el firmware normal |

Motores: A delantero izq, B trasero izq, C delantero der, D trasero der.

## Panel web

```bash
ros2 launch my_robot_bringup test_traccion.launch.py     # tambien arranca traccion_tuner.py
```

Abrir http://localhost:8084 (pagina 8084, rosbridge 9094; sin internet).

- **Manejo**: <kbd>W</kbd>/<kbd>S</kbd> adelante/atras, <kbd>A</kbd>/<kbd>D</kbd> girar (flechas tambien),
  <kbd>Q</kbd>/<kbd>E</kbd> bajar/subir la velocidad lineal (0,05 m/s), <kbd>Z</kbd>/<kbd>C</kbd> bajar/subir
  la angular (0,1 rad/s), <kbd>ESPACIO</kbd> parar. Mientras hay teclas manda `cmd_vel` cada 100 ms.
- **Rumbo**: brujula con las dos agujas (encoders azul, IMU naranja), diferencia, rumbo a 0 y calibrar IMU.
- **Ruedas**: las 4 en su lugar (vista de arriba) con rpm medida (barra), pedida (linea), cruda y duty.
- **PID**: las ganancias en uso en el firmware. Editar (queda en amarillo) y <kbd>ENTER</kbd> o *Aplicar*
  manda solo lo cambiado; <kbd>ESC</kbd> deshace. La proteccion se aplica al tildarla. Abajo, las lineas
  `CONFIG_...` para dejarlas fijas en el `sdkconfig`. Convive con `traccion_tuner.py`: el tuner toma los
  cambios del panel, y si la ESP32 se reinicia (cambia el id de arranque de `pid/actual`) le reenvia los suyos.

## Sintonizar desde ROS

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888      # como siempre
ros2 run my_robot_bringup traccion_tuner.py                     # parametros de ROS <-> firmware
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/prometeo/cmd_vel
```

- `ros2 param set /traccion_tuner kp 0.003` (o `ros2 run rqt_reconfigure rqt_reconfigure`).
- El tuner arranca con los valores del firmware (los de menuconfig). Si el ESP32 se reinicia, le
  vuelve a mandar los suyos.
- Cada cambio queda en el log con su valor de menuconfig (`CONFIG_PROMETEO_LAZO_KP_E4=30`, etc.)
  para dejarlo fijo en el `sdkconfig` cuando este sintonizado.
- Sin el tuner: `ros2 topic pub --once /prometeo/traccion_test/pid/set std_msgs/Float32MultiArray "{data: [0.003, .nan, .nan]}"`.

Graficar en PlotJuggler (QoS best effort): `ruedas` (rpm pedida vs medida, duty) y `pid` (terminos).

## Rumbo encoders vs IMU

El rumbo por encoders usa el ancho efectivo de traccion (`WHEEL_SEPARATION_MM * TURN_FACTOR_PCT`).
Girar en el lugar una vuelta y comparar `rumbo[2]` (giro acumulado de encoders) con lo que giro la
IMU: si los encoders dan **mas**, el robot patina y el ancho efectivo real es mayor ->
`TURN_FACTOR_PCT_nuevo = TURN_FACTOR_PCT * giro_encoders / giro_imu`.
El rumbo de la IMU va de -180 a 180: para una vuelta entera contar las vueltas o girar menos de 180°.
