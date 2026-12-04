#!/usr/bin/env bash
# Arranca, para y revisa toda la pila de PROMETEO en la Jetson Orin.
#
#     ros/jetson_stack.sh start     # contenedores + panel (con la autonomia y la vision YOLO)
#     ros/jetson_stack.sh stop      # para el panel (los contenedores quedan arriba)
#     ros/jetson_stack.sh status    # que esta corriendo
#     ros/jetson_stack.sh logs      # sigue el log del panel
#     ros/jetson_stack.sh build     # colcon build de los paquetes del robot real
#     ros/jetson_stack.sh install   # deja el arranque automatico al prender la Jetson
#
# Se corre en la Jetson, FUERA de los contenedores. Ver Documentacion/JETSON.md.
# El robot no se mueve solo: el panel arranca en MANUAL hasta que alguien lo pase a automatico.
#
# Piezas (todas con --network host):
#   urosagente   micro-ROS agent (UDP 8888), puente con la ESP32
#   yolo_server  YOLO en la GPU (127.0.0.1:8765), imagen ultralytics JetPack 6
#   prometeo     ROS 2 Jazzy: panel.launch.py (que abre la autonomia con el relanzador)
#
# Variables (todas opcionales):
#   CAMARA_IP    IP de la ESP32-CAM (192.168.4.3). Si no responde, el launch la busca en
#                las redes de esta compu (incluida la Wi-Fi compartida: conviene fijarla)
#   VISION_MODE  yolo (por defecto) u opencv
#   EXTRA_ARGS   argumentos extra para panel.launch.py, p. ej. "sin_brazo:=false"
set -uo pipefail

AGENTE="${PROMETEO_AGENTE:-urosagente}"
YOLO="${PROMETEO_YOLO:-yolo_server}"
ROS="${PROMETEO_ROS:-prometeo}"
IMG_YOLO="${PROMETEO_IMG_YOLO:-ultralytics/ultralytics:latest-jetson-jetpack6}"
CAMARA_IP="${CAMARA_IP:-192.168.4.3}"
VISION_MODE="${VISION_MODE:-yolo}"
EXTRA_ARGS="${EXTRA_ARGS:-}"
DOMINIO=33                      # el mismo ROS_DOMAIN_ID que el firmware
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"      # ~/Prometeo
LOG_DENTRO="/root/Prometeo/ros/log/panel.log"                # ros/log/ no entra en git

log() { echo "[$(date '+%F %T')] $*"; }

esperar() {   # esperar <segundos> <comando...>: reintenta cada 2 s
    local limite=$1; shift
    local fin=$((SECONDS + limite))
    until "$@" >/dev/null 2>&1; do
        [ $SECONDS -ge $fin ] && return 1
        sleep 2
    done
}

corriendo() { [ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null)" = "true" ]; }
existe() { docker inspect "$1" >/dev/null 2>&1; }
yolo_listo() { curl -sf -m 3 http://127.0.0.1:8765/health; }
panel_corriendo() {
    corriendo "$ROS" && docker exec "$ROS" bash -c 'ps -eo args | grep -q "[p]anel.launch.py"'
}

# La CPU y la GPU comparten la RAM: con el cache de disco lleno la GPU falla al arrancar
# (CUBLAS_STATUS_ALLOC_FAILED / NvMapMemAllocInternalTagged error 12)
liberar_cache() {
    docker run --rm --privileged --entrypoint sh "$IMG_YOLO" \
        -c 'sync; echo 3 > /proc/sys/vm/drop_caches' >/dev/null 2>&1 \
        && log "cache de disco liberado" || log "AVISO: no pude liberar el cache"
}

iniciar() {   # iniciar <contenedor>: lo arranca si existe y esta parado
    if ! existe "$1"; then log "ERROR: no existe el contenedor $1"; return 1; fi
    corriendo "$1" || { docker start "$1" >/dev/null && log "arranque $1"; }
}

cmd_start() {
    esperar 180 docker info || { log "ERROR: Docker no responde"; return 1; }

    iniciar "$AGENTE" || return 1

    if ! corriendo "$YOLO"; then
        liberar_cache
        iniciar "$YOLO" || return 1
    fi
    # Carga el modelo y calienta la GPU (unos 30 s)
    if esperar 180 yolo_listo; then
        log "YOLO listo"
    else
        log "AVISO: el servidor YOLO no responde; sigo igual (el nodo reintenta)"
    fi

    iniciar "$ROS" || return 1
    if panel_corriendo; then
        log "el panel ya estaba corriendo"
        return 0
    fi
    if ! docker exec "$ROS" test -f /root/Prometeo/ros/install/setup.bash; then
        log "ERROR: falta compilar. Correr: $0 build"
        return 1
    fi
    docker exec -d "$ROS" bash -c "
        export ROS_DOMAIN_ID=$DOMINIO
        source /opt/ros/jazzy/setup.bash
        source /root/Prometeo/ros/install/setup.bash
        mkdir -p \"\$(dirname $LOG_DENTRO)\"
        exec ros2 launch my_robot_bringup panel.launch.py vision_mode:=$VISION_MODE \
            servidor_yolo:=http://127.0.0.1:8765 python_yolo:=python3 \
            camara_ip:=$CAMARA_IP $EXTRA_ARGS > $LOG_DENTRO 2>&1"
    log "panel lanzado (vision $VISION_MODE, camara $CAMARA_IP). Log: $REPO/ros/log/panel.log"
}

cmd_stop() {
    if panel_corriendo; then
        # SIGINT = Ctrl+C: ros2 launch cierra sus nodos ordenadamente
        # (los corchetes evitan que pkill se encuentre a si mismo en la linea de bash -c)
        docker exec "$ROS" bash -c 'pkill -INT -f "[r]os2 launch my_robot_bringup panel.launch.py"'
        for _ in $(seq 15); do panel_corriendo || break; sleep 2; done
        if panel_corriendo; then
            docker exec "$ROS" bash -c 'pkill -KILL -f "[p]anel.launch.py"'
            log "el panel no cerro a tiempo: lo mate"
        fi
        # la autonomia la abre el relanzador como proceso aparte: que no quede huerfana
        docker exec "$ROS" bash -c 'pkill -INT -f "[a]utonomia.launch.py"' || true
        log "panel detenido (contenedores arriba)"
    else
        log "el panel no estaba corriendo"
    fi
}

cmd_status() {
    local n
    for c in "$AGENTE" "$YOLO" "$ROS"; do
        printf '%-12s %s\n' "$c" "$(docker inspect -f '{{.State.Status}} (restart: {{.HostConfig.RestartPolicy.Name}})' "$c" 2>&1)"
    done
    printf '%-12s %s\n' "yolo health" "$(yolo_listo >/dev/null && echo OK || echo 'no responde')"
    printf '%-12s %s\n' "panel" "$(panel_corriendo && echo corriendo || echo parado)"
    if panel_corriendo; then
        n=$(docker exec "$ROS" bash -c "export ROS_DOMAIN_ID=$DOMINIO; source /opt/ros/jazzy/setup.bash; ros2 node list --spin-time 4 2>/dev/null | sort -u | wc -l")
        printf '%-12s %s\n' "nodos" "$n (esperados: 17 con la ESP32 conectada)"
        printf '%-12s %s\n' "body (ESP32)" "$(docker exec "$ROS" bash -c "export ROS_DOMAIN_ID=$DOMINIO; source /opt/ros/jazzy/setup.bash; ros2 node list --spin-time 3 2>/dev/null | grep -c '/prometeo/body'") (esperado: 1)"
        printf '%-12s %s\n' "modo" "$(docker exec "$ROS" bash -c "export ROS_DOMAIN_ID=$DOMINIO; source /opt/ros/jazzy/setup.bash; source /root/Prometeo/ros/install/setup.bash; timeout 5 ros2 topic echo --once /prometeo/estado_selector 2>/dev/null | head -1")"
    fi
}

cmd_logs() { tail -n 40 -f "$REPO/ros/log/panel.log"; }

cmd_build() {
    iniciar "$ROS" || return 1
    docker exec "$ROS" bash -c '
        source /opt/ros/jazzy/setup.bash && cd /root/Prometeo/ros &&
        colcon build --packages-up-to my_robot_bringup prometeo_decision prometeo_navigation \
            prometeo_camera_bridge prometeo_sensores brazo_kinematics huggin_vision'
}

cmd_install() {
    # Politica de reinicio: los tres contenedores vuelven solos cuando Docker arranca
    for c in "$AGENTE" "$YOLO" "$ROS"; do
        existe "$c" && docker update --restart unless-stopped "$c" >/dev/null && log "restart=unless-stopped en $c"
    done
    # Despues de prender la Jetson: lanza el panel (cron del usuario, sin sudo)
    local linea="@reboot sleep 20 && $REPO/ros/jetson_stack.sh start >> \$HOME/prometeo_stack.log 2>&1"
    ( crontab -l 2>/dev/null | grep -v 'jetson_stack.sh start'; echo "$linea" ) | crontab -
    log "cron instalado: $linea"
}

case "${1:-}" in
    start)   cmd_start ;;
    stop)    cmd_stop ;;
    status)  cmd_status ;;
    logs)    cmd_logs ;;
    build)   cmd_build ;;
    install) cmd_install ;;
    *) sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
