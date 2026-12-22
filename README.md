# Prometeo

Robot móvil autónomo para la competencia **CAID 2026** (UTN FRC), desarrollado por el equipo de Robótica e Inteligencia Artificial de la **Fundación Fulgor & Tapuy**.

**Resultado: 3.er puesto.** En la competencia, Prometeo recorrió el laberinto de forma autónoma, agarró los cubos y los dejó en su depósito sin ayuda.

<p align="center">
  <img src="./Documentacion/fotos/prometeo-tres-cuartos.jpg" alt="Prometeo: el robot con el brazo, la cámara y los ultrasonidos" height="300" />
  <img src="./Documentacion/fotos/prometeo-en-accion.gif" alt="Prometeo y su panel web en funcionamiento" height="300" />
  <img src="./Documentacion/fotos/prometeo-panel.jpg" alt="Prometeo junto al panel web abierto en la notebook" height="300" />
</p>

<details>
<summary><strong>📸 Ver más fotos</strong></summary>
<br>
<p align="center">
  <img src="./Documentacion/fotos/prometeo-frente.jpg" alt="Prometeo de frente" height="300" />
  <img src="./Documentacion/fotos/prometeo-lateral.jpg" alt="Prometeo de costado: ruedas, ultrasonidos y brazo" height="300" />
  <img src="./Documentacion/fotos/prometeo-lateral-2.jpg" alt="Prometeo del otro costado" height="300" />
</p>
</details>

## El desafío

"Laberinto inteligente": el robot recorre solo un laberinto siguiendo flechas, junta cubos de colores con un brazo y los lleva a su depósito. El reglamento no permite LiDAR, así que el robot se orienta con 3 ultrasonidos, encoders, una IMU y una cámara.

## Arquitectura: tres pisos y un cuerpo

```
┌──────────────────────────── ROS 2 Jazzy ────────────────────────────┐
│  PISO 3  QUÉ HACER      decisión                                    │
│  PISO 2  CÓMO HACERLO   detector de lugares · mover · mapeo ·       │
│                         exploración · visión · brazo                │
│  PISO 1  QUIÉN MANDA    selector de modo ◄── panel web / joystick   │
└─────────────────────────────┬───────────────────────────────────────┘
                     WiFi · agente micro-ROS
┌─────────────────────────────▼───────────────────────────────────────┐
│  ESP32 (micro-ROS, FreeRTOS): motores con PID · freno de emergencia │
│  3 ultrasonidos · encoders · IMU · servos del brazo y la cámara     │
│  ESP32-CAM: video                                                   │
└─────────────────────────────────────────────────────────────────────┘
```

- Los pisos de arriba **deciden** y los de abajo **ejecutan**.
- La **seguridad vive en la ESP32:** el freno de emergencia corre en una tarea de mayor prioridad y funciona aunque se corte el WiFi.

La documentación técnica completa está en [`Documentacion/ARQUITECTURA.md`](Documentacion/ARQUITECTURA.md).

## Cómo navega

Probamos Nav2 en Gazebo y lo descartamos: con 3 ultrasonidos el mapa de obstáculos queda casi vacío. En su lugar:

- **Detector de lugares:** una máquina de estados sobre los ultrasonidos reconoce pasillos, esquinas, T, puertas y callejones.
- **Mapa como grafo de lugares** (un "mapa de subte"), en vez de un mapa detallado.
- **Exploración con memoria:** prueba las salidas pendientes y, en un callejón, vuelve a la última bifurcación con opciones.
- **Vuelta al inicio con Dijkstra** sobre el grafo, usando lo que el robot ya conoce.

## Ajuste con datos

Cada largada se graba: un grabador guarda todos los tópicos de ROS 2 en el robot, así no se corta si se cae la red. Con esas grabaciones y scripts de medición (`medir_avance.py`, `medir_giro.py`, `medir_fantasmas.py`) ajustamos velocidades, giros y lecturas de los sensores, con una regla: **un cambio por prueba**. El registro de pruebas está en [`Documentacion/PENDIENTES_NAVEGACION.md`](Documentacion/PENDIENTES_NAVEGACION.md).

## Paquetes

| Paquete | Qué hace |
|---|---|
| `prometeo_navigation` | Selector de modo, joystick, detector de lugares, mover, mapeo, exploración, vuelta al inicio y acercamiento al cubo |
| `prometeo_decision` | Lógica de alto nivel: qué hacer en cada momento |
| `prometeo_interfaces` | Mensajes y acciones propias |
| `huggin_vision` / `huggin_vision_msgs` | Visión: flechas, cubos y zonas por color |
| `prometeo_camera_bridge` | Pasa el video de la ESP32-CAM a ROS 2 |
| `prometeo_sensores` | Convierte las distancias en tópicos por sensor |
| `brazo_kinematics` / `brazo_interfaces` | Cinemática inversa del brazo |
| `my_robot_bringup` | Launch files, configuración, panel web y grabador |
| `robot_description`, `gazebo_worlds` | Modelo del robot y mundos de simulación |

Firmware:

| Carpeta | Qué hace |
|---|---|
| `firmware/micro_ros/` | ESP32 principal: motores, ultrasonidos, encoders, IMU, servos y freno |
| `firmware/esp32_cam/` | ESP32-CAM: captura y streaming del video |

## Panel web

Una página conectada a ROS 2 por rosbridge. En modo manual se maneja el robot desde ahí (joystick y botones del brazo); en automático sirve para monitorearlo: cámara, sensores, mapa en vivo y pedidos de ayuda. Tiene botón de pánico.

## Cómo arrancarlo

Los comandos, tópicos y modos están en la sección "Cómo arrancar" de [`Documentacion/ARQUITECTURA.md`](Documentacion/ARQUITECTURA.md).

## Equipo

<!-- CONFIRMAR CON EL EQUIPO antes de publicar: los roles -->

| Integrante | Parte |
|---|---|
| [Micaela Grande](https://github.com/MicaelaGrande) | Arquitectura, navegación autónoma (detector de lugares, mapeo, exploración, vuelta con Dijkstra y acercamiento al cubo), simulación en Gazebo para probar la navegación (laberinto, ultrasonidos, IMU y encoders simulados), panel web, grabador de tópicos y automatización del brazo |
| [Natasha Vodanovich](https://github.com/natashavodanovich) | Decisión (estrategia por colores y órdenes al brazo), encoders y rumbo con la IMU en el firmware, mejoras del panel y de la ESP32-CAM |
| [Ignacio Facello](https://github.com/IgnacioFacello) | Modelo del robot y mundos de Gazebo, primera versión de la visión, firmware de motores (PID por rueda, centrado y protecciones), cinemática inversa del brazo, mejoras del panel e integración en la Jetson |
| Lucía Laszlo | ESP32-CAM y puente de la cámara a ROS 2, visión con YOLO (un modelo entrenado para mejorar la detección) y reconocimiento de la bandeja de depósito |
| Tadeo Chichizola Chera | Hardware: armado del robot, soldadura y conexiones |
