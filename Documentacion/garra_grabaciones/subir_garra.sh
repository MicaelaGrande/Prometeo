#!/bin/bash
# Saca de una grabacion solo los datos de la garra y los sube a GitHub, para el equipo
# que automatiza la garra. Uso, desde ~/Documentos/Robotica/grabar:
#
#   bash subir_garra.sh grabacion_HHMMSS.txt
#
# 1. separar_garra.py escribe garra_HHMMSS.json (pedidos, movimientos del brazo, cubo).
# 2. Lo copia a Documentacion/garra_grabaciones/ del repo.
# 3. Commitea SOLO ese archivo (lo demas sin commitear queda como estaba) y hace push
#    a la rama de trabajo. Si la grabacion no tiene pedidos de la garra, no sube nada.
set -e
REPO=~/Documentos/Robotica/Prometeo
RAMA=prueba/desde-8d98569
DESTINO=Documentacion/garra_grabaciones

grabacion="$1"
if [ -z "$grabacion" ] || [ ! -f "$grabacion" ]; then
    echo "Uso: bash subir_garra.sh grabacion_HHMMSS.txt"; exit 1
fi
nombre=$(basename "$grabacion" .txt)        # grabacion_HHMMSS
json="garra_${nombre#grabacion_}.json"      # garra_HHMMSS.json

cd "$(dirname "$0")"
python3 separar_garra.py "$grabacion"
if ! python3 -c "import json,sys; sys.exit(0 if json.load(open('$json')) else 1)"; then
    echo "La grabacion no tiene pedidos de la garra: no subo nada."; exit 0
fi

rama_actual=$(git -C "$REPO" branch --show-current)
if [ "$rama_actual" != "$RAMA" ]; then
    echo "El repo esta en la rama $rama_actual, no en $RAMA: no subo nada."; exit 1
fi
cp "$json" "$REPO/$DESTINO/"
cd "$REPO"
git add "$DESTINO/$json"
git commit -m "docs(garra): datos de la garra de $nombre" -- "$DESTINO/$json"
git push origin "$RAMA"
echo "Listo: $DESTINO/$json subido a GitHub ($RAMA)."
