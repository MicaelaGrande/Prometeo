#!/usr/bin/env bash
# Arranca (o corta) un recorrido autonomo. Si el panel arranco con grabar:=true, grabador_recorrido lo graba solo.
#
#   correr_autonomo.sh            pasa la llave a AUTO y empieza la grabacion
#   correr_autonomo.sh --parar    termina el recorrido (la llave pasa a TERMINADO)
#   NS=/ correr_autonomo.sh       en Gazebo (sin namespace)
#
# Las grabaciones quedan en ~/prometeo_runs/<fecha_hora>/ (ros2 bag play <carpeta> para verlas).
set -euo pipefail
NS="${NS:-prometeo}"
NS="/${NS#/}"; [ "$NS" = "/" ] && NS=""
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-33}"

if ! ros2 node list 2>/dev/null | grep -q grabador_recorrido; then
  echo "AVISO: no veo el nodo grabador_recorrido (arrancar el panel con grabar:=true). El robot se mueve igual, pero NO se graba." >&2
fi

if [ "${1:-}" = "--parar" ]; then
  PEDIDO=parar
else
  PEDIDO=auto
fi
ros2 topic pub --once --qos-reliability reliable "$NS/modo" std_msgs/msg/String "{data: $PEDIDO}"
if [ "$PEDIDO" = auto ]; then
  echo "Recorrido autonomo iniciado. Se graba en ${DIR_GRABACIONES:-~/prometeo_runs}. Para cortarlo: $0 --parar"
else
  echo "Recorrido terminado."
fi
