#!/usr/bin/env python3
"""Receta del agarre: de la posicion del cubo a los angulos del brazo.

No mueve nada: solo calcula. Quien la use (el nodo de la garra automatica)
manda los angulos por /prometeo/brazo/cmd = [base, hombro, codo, pinza].

La receta copia lo que hizo el operador en los agarres buenos de las
grabaciones (ver TABLA_AGARRES.md):
- hombro y codo fijos (el robot frena siempre a la misma distancia del soporte);
- la base gira hacia el cubo: 100 + GANANCIA_BASE * angulo al cubo.

El brazo esta en el centro del robot, asi que el angulo al cubo se calcula
desde el origen de base_footprint (x adelante, y izquierda), que es como sale
el cubo en /vision/detections.

Para corregirla con grabaciones nuevas:
    python3 receta_agarre.py     # sugiere GANANCIA_BASE, HOMBRO y CODO

Provisorio (11/12/2026): sin cinematica inversa, para la competencia.
"""
import math

# Angulos en grados de servo, como van por /prometeo/brazo/cmd
BASE_CENTRO = 100        # base mirando derecho hacia adelante
BASE_MIN, BASE_MAX = 40, 140
HOMBRO_MIN, HOMBRO_MAX = 0, 150
CODO_MIN, CODO_MAX = 0, 150

# Ajustados con los agarres buenos del 10 y 11/12 (python3 receta_agarre.py)
GANANCIA_BASE = 0.8      # grados de base por grado de angulo al cubo
HOMBRO = 85              # brazo bajado hasta el cubo en el soporte
CODO = 50

PINZA_ABIERTA = 90
PINZA_CERRADA = 40
REPOSO = (100, 18, 4, 40)   # reposo actual del panel (pinza cerrada)

# Distancia del cubo (x, m) en la que el hombro/codo fijos tienen sentido:
# en los agarres buenos el cubo estaba a 0.15-0.17 m del centro del robot.
X_MIN, X_MAX = 0.12, 0.22

# Movimiento: todo el brazo a la vez, de a PASO_GRADOS como maximo por orden,
# una orden cada INTERVALO_S (el operador mandaba de a 4-5 grados).
# PROVISORIO: velocidad sin medir en el robot.
PASO_GRADOS = 5
INTERVALO_S = 0.15


def _limitar(valor, minimo, maximo):
    return max(minimo, min(maximo, valor))


def angulo_al_cubo(x, y):
    """Angulo (grados) hacia el cubo desde el centro del robot; + = izquierda."""
    return math.degrees(math.atan2(y, x))


def angulos_agarre(x, y, ganancia=GANANCIA_BASE, hombro=HOMBRO, codo=CODO):
    """(base, hombro, codo) para agarrar un cubo en (x, y) de base_footprint.

    Devuelve None si el cubo esta fuera de la distancia donde la receta
    funciona: en ese caso conviene acercarse/alejarse o pasar a manual.
    """
    if not X_MIN <= x <= X_MAX:
        return None
    base = BASE_CENTRO + ganancia * angulo_al_cubo(x, y)
    return (round(_limitar(base, BASE_MIN, BASE_MAX)),
            _limitar(hombro, HOMBRO_MIN, HOMBRO_MAX),
            _limitar(codo, CODO_MIN, CODO_MAX))


def poses_clave(x, y, **kw):
    """Las 3 poses del agarre [base, hombro, codo, pinza], o None.

    abajo_abierta: brazo en el cubo con la pinza abierta
    abajo_cerrada: lo mismo con la pinza cerrada (agarrado)
    reposo:        reposo con el cubo
    """
    angulos = angulos_agarre(x, y, **kw)
    if angulos is None:
        return None
    base, hombro, codo = angulos
    return {
        'abajo_abierta': [base, hombro, codo, PINZA_ABIERTA],
        'abajo_cerrada': [base, hombro, codo, PINZA_CERRADA],
        'reposo': list(REPOSO),
    }


def trayectoria(desde, hasta, paso=PASO_GRADOS, pinza_primero=False):
    """Poses intermedias de `desde` a `hasta` con TODO el brazo a la vez.

    Base, hombro y codo avanzan juntos y llegan juntos (mover los servos de a
    uno los quema). Ninguna articulacion salta mas de `paso` grados entre dos
    poses seguidas. pinza_primero: la pinza termina en el primer tercio del
    movimiento (para que este abierta antes de llegar al cubo).
    """
    n = max(1, math.ceil(max(abs(b - a) for a, b in zip(desde, hasta)) / paso))
    if pinza_primero:
        # que la pinza tampoco salte mas de `paso` por pose
        n = max(n, 3 * math.ceil(abs(hasta[3] - desde[3]) / paso))
    poses = []
    for i in range(1, n + 1):
        t = i / n
        tp = min(1.0, 3 * t) if pinza_primero else t
        pose = [round(a + (b - a) * t) for a, b in zip(desde[:3], hasta[:3])]
        pose.append(round(desde[3] + (hasta[3] - desde[3]) * tp))
        poses.append(pose)
    return poses


def secuencia_agarre(x, y, desde=REPOSO, paso=PASO_GRADOS, **kw):
    """Todas las poses a mandar por /prometeo/brazo/cmd, en orden, o None.

    Mandar una cada INTERVALO_S segundos. Tres tramos:
      1. bajar: desde reposo hasta el cubo, base + hombro + codo juntos;
         la pinza se abre al principio del tramo (no abajo: empuja el cubo).
      2. cerrar: solo la pinza, con el brazo quieto en el cubo.
      3. subir: hasta reposo, base + hombro + codo juntos.
    """
    clave = poses_clave(x, y, **kw)
    if clave is None:
        return None
    bajar = trayectoria(list(desde), clave['abajo_abierta'], paso,
                        pinza_primero=True)
    cerrar = trayectoria(clave['abajo_abierta'], clave['abajo_cerrada'], paso)
    subir = trayectoria(clave['abajo_cerrada'], clave['reposo'], paso)
    return bajar + cerrar + subir


def ajustar_desde_grabaciones(filas):
    """Sugiere (ganancia, hombro, codo) con los agarres buenos de tabla_agarres.

    filas: lo que devuelve tabla_agarres.filas(). La ganancia sale de los
    agarres buenos con dato confiable del cubo (minimos cuadrados por el origen);
    hombro y codo, del promedio de todos los buenos. None si no hay datos.
    """
    buenos = [f for f in filas
              if f['accion'] == 'agarrar' and f['res'].startswith('bueno')]
    if not buenos:
        return None
    hombro = sum(f['mov']['hombro'] for f in buenos) / len(buenos)
    codo = sum(f['mov']['codo'] for f in buenos) / len(buenos)
    pares = [(angulo_al_cubo(f['cubo']['x_m'], f['cubo']['y_m']),
              f['mov']['base'] - BASE_CENTRO) for f in buenos if f['cubo']]
    den = sum(a * a for a, _ in pares)
    ganancia = sum(a * b for a, b in pares) / den if den > 1 else None
    return ganancia, hombro, codo, len(buenos), len(pares)


def main():
    import os
    import tabla_agarres
    carpeta = os.path.dirname(os.path.abspath(__file__))
    filas = tabla_agarres.filas(tabla_agarres.leer_pedidos(carpeta))
    ajuste = ajustar_desde_grabaciones(filas)
    if ajuste is None:
        print('No hay agarres buenos en las grabaciones.')
        return
    ganancia, hombro, codo, n, n_cubo = ajuste
    print('Agarres buenos: %d (%d con dato confiable del cubo)' % (n, n_cubo))
    print('Sugerido:  GANANCIA_BASE = %s   HOMBRO = %.0f   CODO = %.0f' % (
        'sin datos' if ganancia is None else '%.2f' % ganancia, hombro, codo))
    print('Actual:    GANANCIA_BASE = %.2f   HOMBRO = %d   CODO = %d' % (
        GANANCIA_BASE, HOMBRO, CODO))
    print()
    print('Receta contra el operador:')
    for f in filas:
        if f['accion'] != 'agarrar' or not f['mov'] or not f['cubo']:
            continue
        c, m = f['cubo'], f['mov']
        r = angulos_agarre(c['x_m'], c['y_m'])
        receta = 'fuera de distancia' if r is None else '[%d, %d, %d]' % r
        print('  %s %s  operador [%d, %d, %d]  receta %s  -> %s' % (
            f['archivo'], f['hora'], m['base'], m['hombro'], m['codo'],
            receta, f['res']))


if __name__ == '__main__':
    main()
