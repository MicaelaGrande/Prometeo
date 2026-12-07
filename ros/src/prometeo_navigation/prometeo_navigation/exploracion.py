# Exploracion con memoria (T4): elige por donde seguir cuando no hay flecha.
# Lo usa el nodo mapeo cuando Decision pide explorar (/decision/explorar).
#
# Son solo cuentas sobre la libreta, sin ROS: se prueban sin robot.
# La logica es la de Documentacion/ARQUITECTURA.md, seccion 6:
#   1. Si en este lugar hay una salida que todavia no se probo, tomar esa.
#   2. Si no (callejon, o ya probo todo), volver hacia el lugar con una salida sin
#      probar que VISITO MAS RECIENTEMENTE, por los caminos ya conocidos. Asi termina la
#      zona que estaba explorando antes de volver hacia la largada (decidido por
#      Micaela, 02/12/2026: antes iba al mas cercano en lugares y, al terminar de rodear
#      la isla, volvia por donde habia venido a una bifurcacion vieja). Empate: el mas
#      cercano.
#   3. Si no queda ninguna en toda la libreta, dar media vuelta (volverse por donde
#      vino; en una isla, por ejemplo, es la unica forma de volver).
# Asi, al rodear una isla y volver a un lugar conocido, no repite la vuelta.

from collections import deque

from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar as AvisoLugar
from prometeo_navigation.libreta import (
    LARGADA, PENDIENTE, direccion_de_salida, salida_hacia)

# El orden en que prueba las salidas pendientes. Adelante primero: no hay que
# acomodarse ni girar (lo mas rapido y con menos riesgo). La libreta despues hace que
# pruebe las otras (decidido por Micaela, 01/12/2026; el 03/12 volvio a este orden
# despues de probar izquierda antes que derecha).
ORDEN_DE_PRUEBA = (AvisoLugar.ADELANTE, AvisoLugar.DERECHA, AvisoLugar.IZQUIERDA)


def exploro_todo(libreta):
    """True si ya anoto algun lugar y no queda ninguna salida sin probar en ninguno:
    no hay nada mas para explorar (07/12: antes daba media vuelta y seguia andando)."""
    return bool(libreta.lugares) and not any(tiene_pendientes(h) for h in libreta.todas_las_hojas())


def tiene_pendientes(hoja):
    return any(s.estado == PENDIENTE for s in hoja.salidas)


def primer_paso_hacia_pendiente(libreta, desde):
    """Por que direccion salir de 'desde' para llegar al lugar con pendientes elegido.

    Recorre la libreta por los caminos ya conocidos (las salidas con lleva_a), de a un
    lugar por vez y empezando por los mas cercanos: es una busqueda en anchura (BFS).
    De los lugares con pendientes a los que se puede llegar, elige el visitado mas
    recientemente (libreta.ultima_visita); si empatan, el primero que encontro (el que
    esta a menos lugares). Devuelve el punto cardinal, o None si no hay ninguno.
    """
    ultima = getattr(libreta, 'ultima_visita', {})
    mejor = None    # (visita, primer_paso)
    por_numero = {hoja.numero: hoja for hoja in libreta.lugares}
    visitados = {desde.numero}
    # Cada elemento: (hoja, direccion del primer paso desde 'desde')
    cola = deque()
    visitados.add(LARGADA)   # la largada no es un lugar de la libreta
    for camino in desde.salidas:
        if camino.lleva_a is not None and camino.lleva_a not in visitados:
            visitados.add(camino.lleva_a)
            cola.append((por_numero[camino.lleva_a], camino.direccion))
    while cola:
        hoja, primer_paso = cola.popleft()
        if tiene_pendientes(hoja):
            visita = ultima.get(hoja.numero, 0)
            if mejor is None or visita > mejor[0]:
                mejor = (visita, primer_paso)
        for camino in hoja.salidas:
            if camino.lleva_a is not None and camino.lleva_a not in visitados:
                visitados.add(camino.lleva_a)
                cola.append((por_numero[camino.lleva_a], primer_paso))
    return mejor[1] if mejor is not None else None


def elegir_salida(libreta, orientacion):
    """La salida (izquierda, adelante, derecha o VUELTA) para pedirle a /mover.

    orientacion: hacia donde mira el robot en el lugar actual (la del aviso).
    None si todavia no hay lugar actual en la libreta.
    """
    hoja = libreta.actual
    if hoja is None:
        return None
    # 1. Una salida sin probar aca
    for salida in ORDEN_DE_PRUEBA:
        direccion = direccion_de_salida(orientacion, salida)
        if any(s.direccion == direccion and s.estado == PENDIENTE for s in hoja.salidas):
            return salida
    # 2. Volver hacia el lugar con pendientes mas cercano
    direccion = primer_paso_hacia_pendiente(libreta, hoja)
    if direccion is not None:
        return salida_hacia(orientacion, direccion)
    # 3. No queda nada sin probar: media vuelta
    return Mover.Goal.VUELTA
