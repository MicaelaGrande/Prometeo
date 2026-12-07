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
#      cercano. Va por el camino MAS RAPIDO (Dijkstra con lo que tardo cada tramo, como
#      la vuelta a la largada; 07/12: antes, por el de menos lugares).
#   3. Si no queda ninguna en toda la libreta: exploro todo. Mapeo no llega a pedir
#      esto (vuelve solo a la largada, ver exploro_todo); si se usa, da media vuelta.
# Asi, al rodear una isla y volver a un lugar conocido, no repite la vuelta.


from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar as AvisoLugar
from prometeo_navigation.libreta import (
    LARGADA, PENDIENTE, direccion_de_salida, salida_hacia)
from prometeo_navigation.vuelta import armar_pasos, tiempos_desde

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


def camino_hacia_pendiente(libreta, desde):
    """El camino hasta el lugar con pendientes elegido: ([(numero, direccion), ...],
    numero del elegido). Los pasos como camino_a_la_largada (el ultimo sale del lugar
    anterior al elegido).

    Adonde: de los lugares con pendientes a los que se puede llegar por caminos
    conocidos, el visitado mas recientemente (libreta.ultima_visita); si empatan, el
    que esta a menos tiempo.
    Por donde: Dijkstra con lo que tardo cada tramo, como la vuelta a la largada
    (07/12: antes era el de menos lugares, aunque tardara mas). No pasa por la largada.
    None si no hay ninguno.
    """
    ultima = getattr(libreta, 'ultima_visita', {})
    tiempos, de_donde = tiempos_desde(libreta, desde, sin_pasar_por=(LARGADA,))
    candidatos = [h for h in libreta.lugares
                  if h.numero != desde.numero and h.numero in tiempos and tiene_pendientes(h)]
    if not candidatos:
        return None
    elegido = max(candidatos, key=lambda h: (ultima.get(h.numero, 0), -tiempos[h.numero]))
    return armar_pasos(de_donde, elegido.numero), elegido.numero


def primer_paso_hacia_pendiente(libreta, desde):
    """Por que punto cardinal salir de 'desde' para ir al lugar con pendientes
    (camino_hacia_pendiente). None si no hay ninguno."""
    camino = camino_hacia_pendiente(libreta, desde)
    return camino[0][0][1] if camino else None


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
