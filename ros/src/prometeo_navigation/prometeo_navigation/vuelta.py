# Vuelta al inicio (T8): el camino mas rapido hasta la largada, por la libreta.
#
# Son solo cuentas, sin ROS: se prueban sin robot.
#
# Usa Dijkstra: como un GPS, busca el camino que suma menos tiempo, probando
# siempre primero el lugar al que se llega mas rapido. El "largo" de cada tramo es
# cuanto se tarda en recorrerlo (ver segundos_del_tramo): con los metros del tramo
# (Salida.metros, de las ruedas) si los sabe, y si no, lo que tardo (Salida.segundos).
# 10/12: los metros primero, porque el tiempo anotado incluye las pausas (la ESP32
# que se corta, la espera de la garra, un "mirar alrededor") y un tramo corto puede
# quedar anotado como larguisimo.
# Solo usa caminos conocidos (lleva_a): nunca entra a un callejon ni a algo sin probar.

import heapq

from prometeo_navigation.libreta import LARGADA

# Un tramo que se conoce pero no se midio (por ejemplo, se recorrio solo de ida y
# no se tomo la hora) cuenta como esto. PROVISORIO: ajustar con los tiempos reales.
SEGUNDOS_SI_NO_SE_SABE = 5.0

# Lo que anda el robot por el pasillo de verdad (velocidad_avance 0.12 en partida.yaml
# da 0.22 m/s reales, medido el 09/12). Pasa los metros a segundos. Si se cambia la
# velocidad, cambiar esto (es para comparar tramos entre si: no tiene que ser exacto).
VELOCIDAD_REAL_M_S = 0.22


def segundos_del_tramo(camino):
    """Cuanto se tarda en recorrer este tramo: por los metros, el tiempo o, si no se sabe nada, 5 s."""
    if camino.metros is not None:
        return camino.metros / VELOCIDAD_REAL_M_S
    if camino.segundos is not None:
        return camino.segundos
    return SEGUNDOS_SI_NO_SE_SABE


def camino_a_la_largada(libreta, desde):
    """Los pasos para volver al inicio: [(numero de lugar, direccion), ...].

    En cada lugar de la lista hay que salir por esa direccion (punto cardinal). El
    ultimo paso es en el lugar que esta unido a la largada (la hoja LARGADA).
    None si no hay camino conocido (por ejemplo, la libreta quedo partida porque
    no se aviso un lugar).
    """
    por_numero = {hoja.numero: hoja for hoja in libreta.todas_las_hojas()}
    mejor = {desde.numero: 0.0}
    de_donde = {}            # lugar -> (lugar anterior, direccion por la que se salio)
    cola = [(0.0, desde.numero)]
    while cola:
        tiempo, numero = heapq.heappop(cola)
        if numero == LARGADA:
            return _armar_pasos(de_donde, numero)
        if tiempo > mejor.get(numero, float('inf')):
            continue                      # ya se llego antes por un camino mas rapido
        for camino in por_numero[numero].salidas:
            if camino.lleva_a is None:
                continue
            nuevo = tiempo + segundos_del_tramo(camino)
            if nuevo < mejor.get(camino.lleva_a, float('inf')):
                mejor[camino.lleva_a] = nuevo
                de_donde[camino.lleva_a] = (numero, camino.direccion)
                heapq.heappush(cola, (nuevo, camino.lleva_a))
    return None


def _armar_pasos(de_donde, llegada):
    pasos = []
    while llegada in de_donde:
        anterior, direccion = de_donde[llegada]
        pasos.append((anterior, direccion))
        llegada = anterior
    return list(reversed(pasos))
