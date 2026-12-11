# Grabaciones de la garra (10/12/2026)

Datos para automatizar la garra. Salen de largadas reales en el laberinto: cada vez que
Decisión pidió "Agarrá el cubo…" o "Soltá el cubo…", el operador movió el brazo a mano
desde el panel y contestó Listo / No pude.

| Archivo | Largada | Qué pasó |
|---|---|---|
| `garra_171601.json` | 10/12 17:16-17:50 | varios pedidos de agarrar; casi todos se cortaron a los 60 s (los botones del panel no respondían) |
| `garra_184230.json` | 10/12 18:42 | **la buena**: agarró el cubo rojo (pedido 3, Listo) y lo llevó a la largada |
| `garra_191902.json` | 10/12 19:19 | un pedido de agarrar sin movimientos: el robot empujó el cubo al acercarse |
| `garra_212427.json` | 10/12 21:24 | agarró el cubo rojo (pedido 3); al soltar el robot quedó de espaldas a la bandeja |

## Formato

Cada archivo es una lista de pedidos. Cada pedido tiene:

- `id`, `accion` (`agarrar` / `soltar`), `color`, `lado` (parte de la bandeja al soltar), `texto` (lo que mostró el panel)
- `inicio`, `fin`, `duracion_s`: hora del pedido y de la respuesta (o del corte a los 60 s)
- `robot_x_y_rumbo`: dónde estaba el robot en el laberinto (m, m, grados)
- `ultrasonidos_izq_der_frente_cm`: los tres ultrasonidos al empezar el pedido
- `cubo_antes`: la última vez que la cámara vio el cubo de ese color antes del pedido. `x` adelante, `y` a la izquierda, `z` altura, en metros, **desde el centro del robot** (marco `base_footprint`), con la confianza y cuántos segundos antes
- `cubo_durante`: la detección más confiable del cubo mientras se movía la garra (de cerca la cámara a veces no lo ve)
- `accion`: `agarrar` (agarrar el cubo) o `soltar` (depositarlo en la bandeja, en la parte `lado`).
- `resultado`: cómo terminó: `listo`, `no_pude` (lo apretaron en el panel) o `sin respuesta`; `respondido_a_las`: a qué hora se apretó (11/12).
- `brazo_real`: dónde estaban DE VERDAD los servos (`/prometeo/servos/estado`), con `t_s`, cada vez que cambian. Los servos van a ~45°/s, así que no coinciden con lo que se mandó (11/12).
- `cubo_despues`: la primera detección del cubo de ese color en los 3 s después de terminar (para saber si lo agarró: si sigue en el soporte).
- `servo_camara` / `camara_derecha` en cada detección: ángulo del servo de la cámara (`/prometeo/camara/cmd`, 90 = derecha). Si se giró desde la página de la ESP32-CAM la visión no se entera y la `y` sale corrida; `null` = no se mandó nunca (derecha).
- `robot_se_movio`: `true` si hubo `cmd_vel` distinto de cero durante el pedido (ese agarre no sirve de ejemplo).
- `cubo_visto`: en cuántas imágenes de la visión se vio el cubo del color pedido durante el pedido (ej. "12 de 40 imagenes"). `cubo_durante` es la más segura, solo de ese color.
- La grabación completa (`grabacion_HHMMSS.txt`) no se borra: el json es un resumen.
- `movimientos`: cada orden que mandó el panel al brazo: `t_s` (segundos desde el inicio del pedido) y los cuatro ángulos `[base, hombro, codo, pinza]` en grados, tal como van por `/prometeo/brazo/cmd` (Float32MultiArray). Reposo: `[100, 30, 20, 90]`; pinza 90 = abierta
- `nota`: por ejemplo "se cortó sin respuesta"

## Cómo sacar los datos de otra grabación

Las grabaciones completas (`grabacion_HHMMSS.txt`, de 8 a 265 MB) quedan en la compu de
Micaela: no entran en git. Con una grabación hecha con `grabar.sh`:

    python3 separar_garra.py grabacion_HHMMSS.txt     # escribe garra_HHMMSS.json

Para sacar los datos y subirlos acá de una vez (desde la compu de Micaela):

    bash subir_garra.sh grabacion_HHMMSS.txt      # separa, commitea solo el json y hace push

`separar_garra.py` es provisorio: solo lee el texto de la grabación, no usa ROS.
