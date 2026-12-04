# huggin_vision — visión de PROMETEO

Detecta **flechas** y **cubos** (rojo, verde y azul) en la imagen de la ESP32-CAM y los
publica en `/vision/detections` (`huggin_vision_msgs/DetectionArray`), con la imagen dibujada
en `/vision/annotated`. Lo usan el panel, `nodo_decision` y `mover`.

Hay dos nodos, y `panel.launch.py` arranca uno u otro con `vision_mode`. Los dos publican en
los mismos tópicos, así que el resto del robot no nota la diferencia.

| `vision_mode` | Nodo | Cómo detecta | Qué hay que instalar |
|---|---|---|---|
| `opencv` (por defecto) | `object_recognition` | Solo por color (HSV) y forma | Nada extra |
| `yolo` | `yolo_recognition` | YOLO detecta qué es y dónde está; OpenCV mide | Ver abajo |

```bash
ros2 launch my_robot_bringup panel.launch.py                      # OpenCV, como siempre
ros2 launch my_robot_bringup panel.launch.py vision_mode:=yolo    # con YOLO
```

**Si no vas a usar YOLO no tenés que instalar nada:** el modo por defecto funciona igual que
antes.

---

## Instalar el modo YOLO (una sola vez por compu)

**Requisitos:** Ubuntu 24.04, ROS 2 Jazzy, internet y ~1,5 GB libres. No hace falta placa de
video: corre en el procesador.

**El modelo (`best.pt`, 20 MB) no está en el repo.** Pedíselo a quien se encarga de la visión.

```bash
# 1. Herramienta para crear entornos de Python (suele faltar en un Ubuntu recién instalado)
sudo apt install python3-venv

# 2. Instalar YOLO y copiar el modelo (unos minutos: descarga ~1 GB)
ros/src/huggin_vision/install_yolo.sh /ruta/donde/guardaste/best.pt

# 3. Compilar como siempre
cd ros
colcon build
source install/setup.bash

# 4. Usarlo
ros2 launch my_robot_bringup panel.launch.py vision_mode:=yolo
```

Qué hace `install_yolo.sh`:

- Crea el entorno de Python `~/prometeo_venv_yolo` con YOLO (`ultralytics`, versión en
  `requirements_yolo.txt`) y PyTorch para CPU. **No toca el Python del sistema ni el de ROS.**
  Solo el nodo YOLO usa ese entorno; el nodo OpenCV sigue con el Python del sistema.
- Fija `numpy` a la versión del sistema, para no romper `cv_bridge`.
- Copia el modelo a `~/prometeo_modelos/best.pt`, donde el panel lo busca por defecto.

**Para deshacerlo:** borrar `~/prometeo_venv_yolo` y `~/prometeo_modelos`.

Si falta algo, el nodo no arranca y dice qué falta (las librerías o el modelo), y sugiere usar
`vision_mode:=opencv`.

**En una Jetson (con GPU):** ver [Documentacion/JETSON.md](../../../Documentacion/JETSON.md): YOLO corre en un contenedor aparte con
la GPU y el nodo de ROS le pide las detecciones por HTTP (`servidor_yolo:=...`).

### Argumentos de `panel.launch.py` para YOLO

| Argumento | Por defecto | Para qué |
|---|---|---|
| `vision_mode` | `opencv` | `opencv` o `yolo` |
| `modelo_yolo` | `~/prometeo_modelos/best.pt` | Otro modelo (`.pt`, `.onnx` o carpeta OpenVINO) |
| `python_yolo` | `~/prometeo_venv_yolo/bin/python3` | Otro entorno de Python con YOLO |
| `servidor_yolo` | (vacio) | URL de `yolo_server.py`: YOLO corre en otro proceso (Jetson, ver JETSON.md) |

---

## Cómo funciona el modo YOLO

Archivos: `yolo_recognition.py` (el nodo ROS) y `yolo_detect.py` (la lógica, sin ROS, se puede
probar con fotos sueltas).

1. **YOLO detecta** cada flecha y cada cubo con su color (`azul`, `roja`, `verde`,
   `cubo_azul`, `cubo_rojo`, `cubo_verde`), y la bandeja de depósito (`caja`, desde `best_v2.pt`). Usa la imagen a 640 px, en CPU: ~90-100 ms por
   imagen.
2. **Un objeto, un color.** Si YOLO marca el mismo objeto con dos colores, queda uno solo. El
   filtro de color decide cuando la diferencia es clara; si no, gana el más seguro de YOLO. A los
   cubos además se les corrige el color si el filtro dice claramente otro.
3. **Dirección de las flechas:** sale de los 2 puntos de YOLO Pose (punta y cola). Es más
   confiable que la forma medida por OpenCV y funciona aunque la flecha se vea pálida.
4. **OpenCV mide** dentro de cada recuadro de YOLO, con las mismas funciones del modo OpenCV:
   la posición y la orientación del cubo, y la distancia y el largo (`close`/`normal`/`far`) de
   la flecha. OpenCV **nunca** agrega un objeto que YOLO no vio.
5. **Flecha que OpenCV no puede medir:** se publica igual con los puntos de YOLO, pero solo si
   YOLO está bastante seguro (`yolo.keypoint_min_confidence`, 0,65). La distancia sale del
   ultrasonido de adelante si hay lectura; si no, se estima y el largo queda vacío.
6. **Bandeja de depósito (`caja`):** hay **una sola**, en el **punto de partida** (zona verde), y
   está pintada con 3 colores, uno por cubo (de frente: izquierda azul, medio verde, derecha
   roja). Si YOLO marca más de una, queda solo la más segura. YOLO encuentra la bandeja y OpenCV busca **adentro
   de su recuadro** dónde está cada color. Se publican en `/vision/detections` con `kind=box`:
   - **la bandeja entera**, con `color` vacío: su centro en el piso (sale del borde de abajo del
     recuadro, donde toca el piso, más medio lado de la bandeja, 30 cm);
   - **una por cada parte que se ve**, con `color=blue|green|red`: el lugar del piso donde se suelta
     ese cubo. Si un color no se distingue, esa parte no se publica.

   Como los colores se miden, cada parte queda bien aunque la bandeja se vea de costado o de atrás.
   Si las 3 aparecen en otro orden que azul-verde-rojo, se publican igual con la confianza a la
   mitad. Las partes no se confunden con zonas. Solo en modo YOLO: el modo OpenCV no ve la
   bandeja. Decisión y navegación todavía no la usan.
7. **Zonas:** apagadas por defecto (ningún nodo las usa y ventanas con luz azulada parecían
   zonas). Se prenden con el parámetro `yolo.zones`.

En el panel, los **recuadros grises** son lo que vio YOLO (con su confianza) y los **dibujos de
color** son lo que se pudo medir.

### Parámetros del nodo (`yolo.*`)

Además de todos los de `config/vision.yaml` (los mismos del modo OpenCV):

| Parámetro | Por defecto | Para qué |
|---|---|---|
| `yolo.model_path` | (lo pone el launch) | Ruta del modelo |
| `yolo.confidence` | 0.40 | Confianza mínima de YOLO |
| `yolo.imgsz` | 640 | Tamaño de entrada de la red |
| `yolo.device` | `cpu` | `cpu` (o `cuda` si hubiera placa NVIDIA) |
| `yolo.box_padding` | 0.15 | Cuánto se agranda el recuadro antes de medir |
| `yolo.keypoint_min_confidence` | 0.65 | Confianza mínima de una flecha sin confirmación de color |
| `yolo.zones` | `false` | Buscar también zonas |

Se pueden cambiar en vivo, por ejemplo:

```bash
ros2 param set /prometeo/vision_node yolo.keypoint_min_confidence 0.7
```

---

## Pendientes conocidos

- El umbral 0,65 y la corrección de color del cubo se ajustaron con una cámara de prueba: hay
  que revisarlos con la cámara del robot.
- Los rangos de color (`hsv.*` en `config/vision.yaml`) y la calibración son de la cámara
  anterior. Con la cámara nueva el verde se ve pálido y el cilindro negro pasa por azul:
  conviene recalibrar los dos.
- Bandeja: confirmar con la cámara real que sus colores entran en los rangos `hsv.*` (los
  mismos de los cubos), y que el piso verde de la zona de partida que la rodea no se mezcla con
  su parte verde (el medio).
- Reentrenar YOLO con fotos de la cámara del robot (a veces duda entre cubo verde y azul).

## Problemas comunes

- **`colcon build` falla en un paquete de mensajes** ("existing path cannot be removed"): la
  compu tenía cosas compiladas con `--symlink-install`. Compilar una vez con
  `colcon build --cmake-clean-cache`.
- **El panel no muestra video en modo YOLO, pero el nodo dice "Modelo YOLO ... cargado":** no
  le llegan imágenes. Es la cámara, no YOLO (ver `buscar_camara.py`).
- **El video del panel va más lento en modo YOLO:** el panel muestra la imagen ya procesada.
  Sin placa de video, YOLO procesa ~5-10 imágenes por segundo.
