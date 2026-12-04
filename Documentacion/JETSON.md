# YOLO en la Jetson Orin (GPU) con ROS 2 en Docker

Guia para correr la vision con `vision_mode:=yolo` en la Jetson, usando la GPU.

## Por que dos contenedores

| Pieza | Donde corre | Por que |
|---|---|---|
| Todo ROS 2 (`yolo_recognition`, panel, navegacion...) | contenedor `prometeo` (`ros:jazzy`, Ubuntu 24.04, Python 3.12) | Es el entorno del proyecto |
| YOLO (PyTorch + GPU) | contenedor `yolo_server` (`ultralytics/ultralytics:latest-jetson-jetpack6`, Python 3.10) | Los wheels de PyTorch con GPU para JetPack 6 son solo para Python 3.10, no hay para el 3.12 de Jazzy |

```
camara -> /camera/image_raw -> [yolo_recognition]  --JPEG por HTTP-->  [yolo_server]
                                 (contenedor prometeo)   127.0.0.1:8765   (GPU, best.pt)
                              <-- cajas + keypoints (JSON) --
                              OpenCV mide, publica /vision/detections y /vision/annotated
```

Los dos contenedores usan `--network host`, por eso el nodo ve el servidor en `127.0.0.1`.
El nodo no carga PyTorch ni ultralytics: solo manda la imagen y recibe las cajas.

**Probado en:** Jetson Orin Nano (modo 25 W), JetPack 6.2 (L4T R36.4.7), Ubuntu 22.04 en el
host. Con una imagen sintetica el nodo hace ~6 img/s (servidor ~37 ms, nodo completo ~165 ms
por imagen). Falta probarlo con la camara real.

---

## 1. Una sola vez

### 1.1 Requisitos
- Jetson con internet (Wi-Fi) para bajar la imagen de Docker (~15 GB, ~15-30 min). El cable al
  router `prometeo` (192.168.4.x) no tiene internet: la Wi-Fi tiene que estar conectada.
- Tu usuario en el grupo `docker` (`groups` lo muestra).
- El modelo. **No esta en el repo.** Copiarlo a la Jetson:
  ```bash
  scp best.pt <usuario>@192.168.4.6:~/prometeo_modelos/best.pt
  ```
  (Si te llego como `best.pt.zip` es el mismo archivo, un `.pt` ya es un zip: solo renombrarlo.)

### 1.2 Bajar la imagen de YOLO
```bash
docker pull ultralytics/ultralytics:latest-jetson-jetpack6
```

### 1.3 Contenedor de ROS (`prometeo`)
Tiene que existir con `--runtime nvidia`, y con el repo y el modelo montados:
`~/Prometeo -> /root/Prometeo` y `~/prometeo_modelos -> /root/prometeo_modelos`
(ya esta asi en la Jetson del proyecto).

Compilar dentro del contenedor:
```bash
docker start prometeo
docker exec -it prometeo bash
source /opt/ros/jazzy/setup.bash
cd /root/Prometeo/ros
colcon build --packages-up-to huggin_vision my_robot_bringup
source install/setup.bash
```
Usar **el mismo modo de build siempre** (con o sin `--symlink-install`). Si cambia, falla con
`failed to create symbolic link ... existing path cannot be removed`. Se arregla borrando solo
la carpeta del paquete que falla: `rm -rf build/<paquete>` y compilando de nuevo.

---

## 2. Cada vez que se usa

### 2.1 Liberar memoria y arrancar el servidor YOLO
La Jetson comparte la RAM entre CPU y GPU. Si el cache de disco la ocupa, la GPU falla con
`CUBLAS_STATUS_ALLOC_FAILED` / `NvMapMemAllocInternalTagged ... error 12`. Antes de arrancar
(sobre todo despues de prender la Jetson o de copiar archivos grandes):

```bash
docker run --rm --privileged --entrypoint sh ultralytics/ultralytics:latest-jetson-jetpack6 \
    -c "sync; echo 3 > /proc/sys/vm/drop_caches"
free -m        # "free" tiene que quedar en varios GB
```

Arrancar el servidor (la primera vez; despues queda con `--restart unless-stopped`):
```bash
docker run -d --name yolo_server --restart unless-stopped --runtime nvidia --network host \
    -v $HOME/Prometeo:/ws -v $HOME/prometeo_modelos:/m \
    ultralytics/ultralytics:latest-jetson-jetpack6 \
    python3 /ws/ros/src/huggin_vision/huggin_vision/yolo_server.py --model /m/best.pt --device 0
```

Comprobar (tarda ~30 s en cargar el modelo y calentar la GPU):
```bash
docker logs yolo_server | tail -2    # "YOLO /m/best.pt listo en 127.0.0.1:8765 (device 0) ..."
curl -s localhost:8765/health         # {"ok": true, "names": {...6 clases...}}
```

Si ya existe y quedo parado: `docker start yolo_server`. Si hay que recrearlo:
`docker rm -f yolo_server` y volver a correr el `docker run`.

### 2.2 Lanzar ROS con YOLO
```bash
docker start prometeo
docker exec -it prometeo bash
source /opt/ros/jazzy/setup.bash && source /root/Prometeo/ros/install/setup.bash

ros2 launch my_robot_bringup panel.launch.py vision_mode:=yolo \
    servidor_yolo:=http://127.0.0.1:8765 python_yolo:=python3
```
- `servidor_yolo`: URL del servidor. Vacio (por defecto) = YOLO corre dentro del nodo, como antes.
- `python_yolo:=python3`: el contenedor no tiene el venv de `install_yolo.sh`, usa el Python
  del sistema (el nodo solo necesita OpenCV y numpy).

Solo el nodo de vision, sin el panel:
```bash
ros2 run huggin_vision yolo_recognition --ros-args -r __ns:=/prometeo -r __node:=vision_node \
    --params-file $(ros2 pkg prefix my_robot_bringup)/share/my_robot_bringup/config/vision.yaml \
    -p yolo.server_url:=http://127.0.0.1:8765
```

### 2.3 Que tiene que verse
En el log del nodo, cada 5 s:
```
YOLO remoto en http://127.0.0.1:8765 (sin cargar el modelo aqui)
6.0 img/s, YOLO 80 ms, total 165 ms por imagen
```
Topics: `/vision/detections` y `/vision/annotated` (recuadros grises = lo que vio YOLO).
`ros2 topic hz /vision/annotated` para la frecuencia.

---

## 2.4 Arranque automatico y manejo de toda la pila

`ros/jetson_stack.sh` (en la Jetson, fuera de los contenedores) hace los pasos de 2.1 y 2.2 y
deja todo andando: agente micro-ROS, servidor YOLO (liberando antes el cache de RAM), el
contenedor `prometeo` y `panel.launch.py` con la autonomia y la vision YOLO.

```bash
cd ~/Prometeo
ros/jetson_stack.sh build      # una vez, y despues de cada git pull (colcon build en el contenedor)
ros/jetson_stack.sh install    # una vez: restart=unless-stopped en los 3 contenedores + cron @reboot
ros/jetson_stack.sh start      # arranca todo (es idempotente: no duplica el panel)
ros/jetson_stack.sh status     # contenedores, YOLO, nodos (17), body (1) y modo del selector
ros/jetson_stack.sh logs       # log del panel (ros/log/panel.log, no entra en git)
ros/jetson_stack.sh stop       # para el panel y la autonomia (los contenedores quedan arriba)
```

- Al prender la Jetson: Docker levanta los contenedores (politica de reinicio) y 20 s despues
  cron corre `jetson_stack.sh start`. El log del arranque queda en `~/prometeo_stack.log`.
- **Los dos paneles, desde cualquier compu de la red** (mismo servidor, mismos nodos):
  `http://<ip-de-la-jetson>:8082/v1` es el panel de una pantalla (`/` tambien lo abre) y
  `http://<ip-de-la-jetson>:8082/v2` el de pestanas. Cada uno tiene un link al otro arriba a
  la derecha. Usan los puertos 8082 (pagina), 9092 (rosbridge) y 8083 (video): tienen que estar
  abiertos hacia la Jetson. La IP de la camara se cambia en vivo desde el panel v1.
- El robot **no se mueve solo**: el panel arranca en MANUAL hasta que alguien lo pase a automatico.
- `CAMARA_IP` (por defecto `192.168.4.3`), `VISION_MODE` (`yolo`/`opencv`) y `EXTRA_ARGS`
  (p. ej. `EXTRA_ARGS="sin_brazo:=false"`) se pueden cambiar con variables de entorno. Fijar la
  IP de la camara conviene: si no responde, el launch la busca en todas las redes de la Jetson,
  incluida la Wi-Fi compartida con otras maquinas. Mejor reservarle la IP en el router.
- Si cambias algo en el codigo ROS: `git pull`, `jetson_stack.sh build`, `jetson_stack.sh stop`,
  `jetson_stack.sh start`. Si cambias `yolo_server.py`: ademas `docker restart yolo_server`.

## 3. Parametros utiles

| Parametro | Donde | Para que |
|---|---|---|
| `yolo.server_url` | nodo (`servidor_yolo` en el launch) | URL del servidor; vacio = YOLO local |
| `yolo.confidence`, `yolo.imgsz` | nodo, en vivo (`ros2 param set`) | Se mandan al servidor en cada imagen |
| `--device` | `yolo_server.py` | `0` = GPU, `cpu` = procesador |
| `--port`, `--host` | `yolo_server.py` | Por defecto `127.0.0.1:8765`. Con `--host 0.0.0.0` otra compu puede usar la GPU de la Jetson |

`yolo.device` del nodo **no cambia nada con servidor remoto**: manda el dispositivo el
servidor (`--device`).

---

## 4. Problemas conocidos

| Sintoma | Causa / solucion |
|---|---|
| `CUBLAS_STATUS_ALLOC_FAILED`, `NvMapMemAllocInternalTagged ... error 12` al arrancar el servidor | La RAM compartida esta llena de cache: hacer el paso 2.1 (liberar memoria) y reiniciar `docker restart yolo_server` |
| `docker pull` falla con `lookup registry-1.docker.io ... i/o timeout`, o `Network is unreachable` | La Jetson no tiene internet (Wi-Fi caida). `nmcli dev wifi connect <SSID> password <clave>` |
| El nodo avisa `El servidor YOLO ... no responde` | `docker ps` (esta `yolo_server`?), `docker logs yolo_server`, `curl localhost:8765/health` |
| El servidor tarda ~270 ms por imagen | Era la version con un hilo por pedido (CUDA lento en hilos nuevos). `yolo_server.py` ya es de un solo hilo a proposito: no volver a `ThreadingHTTPServer` |
| `failed to create symbolic link ...` al compilar | Mezcla de `--symlink-install` y build normal. Ver 1.3 |
| `Trying to set parameter 'yolo.device' to '0' of type 'INTEGER'` | En la linea de comandos `0` se interpreta como numero. No hace falta: el dispositivo lo fija el servidor |
| `nvidia-smi` no muestra procesos | Normal en Jetson (memoria unificada). Para ver la GPU: `sudo tegrastats` |

## 5. Detener / deshacer
```bash
docker stop yolo_server          # libera la GPU y ~1-2 GB de RAM
docker rm -f yolo_server         # lo borra (la imagen queda)
```
`vision_mode:=opencv` sigue funcionando sin nada de esto.

## 6. Pendientes
- Probar con la camara real (esta guia se probo con una imagen sintetica) y con el panel completo.
- Exportar a TensorRT (`format=engine`) para bajar los ~37 ms del servidor.
- El nodo tarda ~165 ms por imagen: ~80 ms es YOLO (JPEG + HTTP + Python en Arm) y el resto,
  OpenCV midiendo y publicando. Hay margen para optimizar.
