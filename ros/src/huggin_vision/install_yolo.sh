#!/usr/bin/env bash
# Prepara esta compu para vision_mode:=yolo. Se corre una sola vez:
#
#     ros/src/huggin_vision/install_yolo.sh [ruta/al/modelo.pt]
#
# 1. Crea el entorno de Python ~/prometeo_venv_yolo con YOLO (ultralytics) y PyTorch
#    para CPU. Ve los paquetes del sistema y de ROS (--system-site-packages), y fija
#    numpy a la version del sistema para no romper cv_bridge.
# 2. Copia el modelo a ~/prometeo_modelos/best.pt (lo que usa panel.launch.py por defecto).
#
# No toca el Python del sistema ni el de ROS: borrar ~/prometeo_venv_yolo lo deshace.
set -euo pipefail

VENV="${PROMETEO_VENV_YOLO:-$HOME/prometeo_venv_yolo}"
MODELOS="$HOME/prometeo_modelos"
AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODELO="${1:-}"

echo "== Entorno de Python: $VENV"
if [ ! -x "$VENV/bin/python3" ]; then
    /usr/bin/python3 -m venv --system-site-packages "$VENV"
fi
PIP="$VENV/bin/python3 -m pip"

# numpy igual al del sistema: cv_bridge (ROS) esta compilado contra esa version
NUMPY="$(/usr/bin/python3 -c 'import numpy; print(numpy.__version__)')"
CONSTRAINTS="$(mktemp)"
trap 'rm -f "$CONSTRAINTS"' EXIT
echo "numpy==$NUMPY" > "$CONSTRAINTS"
echo "   numpy fijado en $NUMPY"

$PIP install --upgrade pip
# PyTorch solo CPU: mucho mas chico que el de CUDA
$PIP install -c "$CONSTRAINTS" torch torchvision \
    --index-url https://download.pytorch.org/whl/cpu
$PIP install -c "$CONSTRAINTS" -r "$AQUI/requirements_yolo.txt"

echo "== Comprobando"
"$VENV/bin/python3" -c "
import numpy, torch, ultralytics, cv2
print('   numpy', numpy.__version__, '| torch', torch.__version__,
      '| ultralytics', ultralytics.__version__, '| opencv', cv2.__version__)"

echo "== Modelo"
mkdir -p "$MODELOS"
if [ -n "$MODELO" ]; then
    cp -v "$MODELO" "$MODELOS/best.pt"
elif [ -f "$MODELOS/best.pt" ]; then
    echo "   ya esta en $MODELOS/best.pt"
else
    echo "   FALTA: copiar el modelo a $MODELOS/best.pt"
    echo "   (o correr de nuevo: $0 ruta/al/best.pt)"
fi

echo
echo "Listo. Compilar y lanzar:"
echo "   cd ros && colcon build --packages-select huggin_vision my_robot_bringup"
echo "   source install/setup.bash"
echo "   ros2 launch my_robot_bringup panel.launch.py vision_mode:=yolo"
