# La logica de GRABAR un recorrido: cuando empezar, cuando parar y como se llama la carpeta.
#
# Es Python comun, sin nodos de ROS, asi se prueba sin robot (ver test/test_grabacion.py).
# El nodo que la usa esta en grabador_recorrido.py.

from datetime import datetime

# Textos del modo (los mismos de prometeo_interfaces/msg/Modo.msg, sin importarlo para
# poder probar esto sin compilar nada)
MODO_AUTO = 'auto'
MODO_TERMINADO = 'terminado'
REINICIANDO = 'REINICIANDO'

EMPEZAR = 'empezar'
PARAR = 'parar'


def accion_por_modo(modo, grabando):
    """Que hacer cuando la llave pasa a `modo`: EMPEZAR, PARAR o None (nada)."""
    if modo == MODO_AUTO and not grabando:
        return EMPEZAR
    if modo == MODO_TERMINADO and grabando:
        return PARAR
    return None


def accion_por_relanzador(estado, grabando):
    """Reiniciar corta el recorrido en curso: se cierra la grabacion."""
    if estado == REINICIANDO and grabando:
        return PARAR
    return None


def nombre_carpeta(ahora=None):
    """Carpeta de un recorrido: 2026-12-03_14-05-09."""
    return (ahora or datetime.now()).strftime('%Y-%m-%d_%H-%M-%S')


def armar_topics(ns, relativos, globales):
    """Nombres completos a grabar: los relativos van con el namespace delante."""
    prefijo = '/' + ns.strip('/') if ns.strip('/') else ''
    return [prefijo + '/' + t.strip('/') for t in relativos] + list(globales)


def comando_grabar(carpeta, topics, formato='mcap'):
    """El comando de ros2 bag record.

    No hace falta pedir best_effort: rosbag2 mira el QoS de cada publicador y se adapta,
    asi tambien se graban los topics best effort de la ESP32 (distancias, velocidades...).
    """
    return ['ros2', 'bag', 'record', '-o', carpeta, '-s', formato] + list(topics)
