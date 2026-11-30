# Reconstruir micro-ROS (después de cambiar `app-colcon.meta`)

## ¿Cuándo hace falta?

Cuando cambia `firmware/micro_ros/app-colcon.meta`. Ese archivo dice cuántos publishers y
suscripciones puede tener el firmware (`RMW_UXRCE_MAX_PUBLISHERS` / `RMW_UXRCE_MAX_SUBSCRIPTIONS`).
Esos números quedan **grabados dentro de la librería de micro-ROS** cuando se compila, y la
librería está **fuera del repo**, en `~/esp_components/micro_ros_espidf_component`.

Por eso `git pull` no alcanza: **cada persona lo tiene que hacer una vez en su compu**.

**Si no se hace:** el firmware compila bien, pero en la placa falla al conectarse al agente
(un `Fallo en linea ...` al crear un publisher o una suscripción) y no aparecen los topics nuevos.

Último cambio: rama `feature/firmware/imu`. Se pasó de 6/6 a **8/8** para los topics de la IMU.

## ¿Por qué no `idf.py clean-microros`?

`clean-microros` también borra el **código fuente** de micro-ROS. En el siguiente `build` lo vuelve
a bajar todo de GitHub (~430 MB), lo que necesita internet y trae la versión más nueva, que puede no
ser la que ya funcionaba. Los pasos de abajo borran **solo lo compilado**: se recompila con las mismas
versiones que ya tenés y sin bajar nada.

## Pasos

Los comandos se pueden ejecutar **desde cualquier carpeta**: los pasos 1 y 2 usan rutas completas
(`~` es tu carpeta personal) y el paso 3 entra solo a la carpeta del firmware.

**Antes del paso 3:** tener cargado ESP-IDF en esa terminal, igual que para cualquier `idf.py build`
(por ejemplo `. ~/.espressif/v5.5.5/esp-idf/export.sh`; la ruta depende de dónde lo instaló cada uno).

### 1. Respaldo (~450 MB)

El respaldo va **fuera** de `~/esp_components`: ESP-IDF toma cada carpeta de ahí como un componente,
y con dos copias de micro-ROS el build falla con
`add_custom_target cannot create target "clean-microros" because another target with the same name already exists`.

```bash
cp -a ~/esp_components/micro_ros_espidf_component ~/micro_ros_espidf_component.respaldo
```

### 2. Borrar solo lo compilado

```bash
cd ~/esp_components/micro_ros_espidf_component
rm -rf libmicroros.a include micro_ros_src/build micro_ros_src/install micro_ros_src/log
```

### 3. Compilar el firmware (micro-ROS se reconstruye solo; tarda varios minutos)

Cambiar la ruta por la del repo en tu compu:

```bash
cd ~/Documents/Robotica/Prometeo/firmware/micro_ros
idf.py build
```

## Verificar

```bash
grep -n "RMW_UXRCE_MAX_PUBLISHERS\|RMW_UXRCE_MAX_SUBSCRIPTIONS" \
    ~/esp_components/micro_ros_espidf_component/include/rmw_microxrcedds_c/config.h
```

Tiene que mostrar los números de `app-colcon.meta` (hoy: `8` y `8`).

Si está bien, borrar el respaldo:

```bash
rm -rf ~/micro_ros_espidf_component.respaldo
```

## Si algo salió mal: volver a como estaba

```bash
rm -rf ~/esp_components/micro_ros_espidf_component
mv ~/micro_ros_espidf_component.respaldo ~/esp_components/micro_ros_espidf_component
```

## En la misma rama: el servo de la cámara

En `feature/firmware/imu` el servo 1 (cámara) quedó sin conectar, porque la cámara la mueve la
ESP32-CAM y su pin (GPIO0) ahora es el SDA de la IMU. El `sdkconfig` no se sube a git, así que en
cada compu sigue diciendo `SERVO_1_PIN=0`. Si no se cambia, la compilación se corta con:

```
El servo 1 (camara) usa el pin de la IMU: poner PROMETEO_SERVO_1_PIN en -1 en menuconfig
```

Arreglo: `idf.py menuconfig` → *Prometeo - Pines de servos* → *Servo 1 (camara)* → `-1`.
Después se puede chequear con `python3 firmware/scripts/check_pins.py` (desde la raíz del repo).
