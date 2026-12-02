# PROMETEO — Sistema de visión híbrido V1

## Descripción

Sistema experimental de percepción para PROMETEO, desarrollado mediante ROS 2 Jazzy, YOLO Pose y OpenCV.

YOLO es el único responsable de la detección y clasificación de objetos. OpenCV se utiliza exclusivamente para obtener información geométrica de los objetos previamente detectados.

## Funcionalidades

- Detección de cubos rojos, verdes y azules.
- Detección de flechas rojas, verdes y azules.
- Estimación de posición, orientación, dirección y longitud.
- Asociación entre detecciones YOLO y contornos OpenCV.
- Recuperación local de contornos de flechas verdes.
- Visualización integrada mediante RQT.
- Compatibilidad con las interfaces geométricas existentes de PROMETEO.

## Requisitos

- Ubuntu 24.04.
- ROS 2 Jazzy.
- Python 3.12.
- ESP32-CAM con sensor OV3660.
- Paquetes originales de visión y cámara de PROMETEO.

## Instalación del entorno Python

Desde la raíz del repositorio:

```bash
python3 -m venv ~/.venvs/prometeo_yolo

source ~/.venvs/prometeo_yolo/bin/activate

python3 -m pip install -r ros/src/prometeo_yolo/requirements.txt

python3 -m pip check

deactivate
```

## Compilación

Con los paquetes originales de cámara y visión previamente compilados:

```bash
source /opt/ros/jazzy/setup.bash

cd ros

source install_camara/setup.bash

colcon --log-base log_yolo build \
  --base-paths src/prometeo_yolo \
  --build-base build_yolo \
  --install-base install_yolo \
  --packages-select prometeo_yolo \
  --symlink-install

source install_yolo/setup.bash
```

## Ejecución

Desde una terminal sin entornos virtuales activos:

```bash
source /opt/ros/jazzy/setup.bash

source ros/install_camara/setup.bash

source ros/install_yolo/setup.bash

ros2 launch prometeo_yolo vision_hybrid.launch.py \
  camera_ip:=172.16.0.117 \
  visualize:=true
```

Reemplazar la dirección IP por la correspondiente a la ESP32-CAM.

En RQT seleccionar `/hybrid/combined`.

## Tópicos principales

| Tópico | Descripción |
|---|---|
| `/camera/image_raw` | Imagen original |
| `/hybrid/combined` | Visualización híbrida |
| `/hybrid/detections` | Detecciones con geometría calculada |
| `/hybrid/status` | Diagnóstico, confianza y tiempos de procesamiento |

## Visualización

- Verde: detección YOLO con geometría válida.
- Celeste: geometría obtenida mediante recuperación local del contorno.
- Naranja: detección YOLO sin geometría válida.

## Mejoras del firmware

- Frecuencia XCLK aumentada de 10 MHz a 20 MHz.
- Dos buffers de captura.
- Modo CAMERA_GRAB_LATEST.
- Ahorro energético Wi-Fi desactivado.
- Resolución VGA de 640 × 480 conservada.

## Resultados preliminares

| Métrica | Original | Optimizado |
|---|---:|---:|
| Streaming HTTP | 6,04 FPS | 21,14 FPS |
| Camera Bridge | 2,90 FPS | 8,43 FPS |
| Sistema híbrido | 2,58 FPS | 4,59 FPS |
| Latencia promedio del ping | 80,83 ms | 18,53 ms |

Las mediciones corresponden a pruebas experimentales realizadas durante el desarrollo.

## Limitaciones y mejoras pendientes

- Optimización de velocidad y latencia.
- Estabilización de la geometría entre fotogramas.
- Aprovechamiento de los keypoints de YOLO Pose.
- Reconocimiento de zonas.
- Validación cuantitativa de posición y orientación.
- Validación prolongada de estabilidad del firmware a 20 MHz.
- Verificación de instalación de dependencias en otras computadoras.
- Integración con navegación autónoma.

## Estado

V1 experimental destinada a pruebas por parte del equipo.

El sistema original de OpenCV se conserva. El nodo híbrido utiliza tópicos independientes para evitar interferencias con la navegación existente.
## Prueba en el panel de navegación

El panel conserva OpenCV por defecto. Para probar YOLO con el Camera Bridge del
panel, cargar ROS y los workspaces compilados de esta rama y ejecutar:

```bash
export ROS_DOMAIN_ID=33
ros2 launch my_robot_bringup panel.launch.py vision_mode:=hybrid \
  python_yolo:="$HOME/.venvs/prometeo_yolo/bin/python3"
```

La ruta `python_yolo` debe apuntar a un entorno que tenga las dependencias del
paquete y acceso a ROS 2. La cámara, la calibración y los paquetes ROS deben
estar configurados antes de iniciar. La imagen combinada aparece en el panel;
las detecciones permanecen en `/hybrid/detections` y no alimentan navegación
ni decisión. El launch independiente sigue disponible para pruebas con RQT.
Si se deshabilita `camara` o `vision`, no se inicia el detector híbrido.
