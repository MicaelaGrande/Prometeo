# Pruebas de la libreta. pytest corre cada funcion que empieza con test_.
# assert significa "esto tiene que ser verdad": si no lo es, la prueba falla.
#
# Se corren desde la carpeta ros/src/prometeo_navigation con:
#   source ../../install/setup.bash && python3 -m pytest test/test_libreta.py -v

import math
from types import SimpleNamespace

import pytest

from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar as AvisoLugar
from prometeo_navigation.libreta import (
    ESTE, LARGADA, Libreta, Lugar, NORTE, OESTE, PENDIENTE, PROBADA, Salida, SUR,
    correccion_de_ancla,
    direccion_de_salida,
    rumbo_de,
    salida_hacia)


def test_una_salida_nueva_arranca_pendiente():
    salida = Salida('norte')

    assert salida.direccion == 'norte'
    assert salida.estado == PENDIENTE
    assert salida.lleva_a is None  # todavia no sabemos adonde lleva


def test_un_lugar_guarda_su_posicion_y_sus_salidas():
    lugar = Lugar(1, 1.20, 0.40, 'bifurcacion', [Salida('norte'), Salida('este')])

    assert lugar.numero == 1
    assert lugar.x == 1.20
    assert lugar.y == 0.40
    assert lugar.tipo == 'bifurcacion'
    assert len(lugar.salidas) == 2  # len cuenta los elementos de una lista
    assert lugar.salidas[0].direccion == 'norte'  # la primera de la lista es la 0


def test_cada_lugar_tiene_su_propia_lista_de_salidas():
    lugar_1 = Lugar(1, 0.0, 0.0, 'curva')
    lugar_2 = Lugar(2, 1.0, 0.0, 'curva')

    lugar_1.salidas.append(Salida('norte'))  # append agrega al final de la lista

    assert len(lugar_1.salidas) == 1
    assert len(lugar_2.salidas) == 0


# ===== Puntos cardinales =====
# Orientacion de /odom: 0 = norte (como arranco), pi/2 = oeste, pi = sur, -pi/2 = este.

def test_al_arrancar_mira_al_norte():
    assert rumbo_de(0.0) == NORTE


def test_rumbo_de_los_cuatro_lados():
    assert rumbo_de(math.pi / 2) == OESTE
    assert rumbo_de(math.pi) == SUR
    assert rumbo_de(-math.pi) == SUR
    assert rumbo_de(-math.pi / 2) == ESTE


def test_rumbo_redondea_un_giro_de_mas_o_de_menos():
    assert rumbo_de(math.radians(80)) == OESTE
    assert rumbo_de(math.radians(100)) == OESTE
    assert rumbo_de(math.radians(-170)) == SUR
    assert rumbo_de(math.radians(5)) == NORTE


def test_mirando_al_norte_la_izquierda_es_el_oeste():
    assert direccion_de_salida(0.0, AvisoLugar.IZQUIERDA) == OESTE
    assert direccion_de_salida(0.0, AvisoLugar.DERECHA) == ESTE
    assert direccion_de_salida(0.0, AvisoLugar.ADELANTE) == NORTE


def test_mirando_al_oeste_la_izquierda_es_el_sur():
    assert direccion_de_salida(math.pi / 2, AvisoLugar.IZQUIERDA) == SUR
    assert direccion_de_salida(math.pi / 2, AvisoLugar.DERECHA) == NORTE


def test_atras_es_por_donde_vino():
    assert direccion_de_salida(0.0, Mover.Goal.VUELTA) == SUR


def test_salida_mal_escrita_no_tiene_direccion():
    assert direccion_de_salida(0.0, 'izqierda') is None


def test_salida_hacia_es_lo_contrario():
    assert salida_hacia(0.0, OESTE) == AvisoLugar.IZQUIERDA
    assert salida_hacia(0.0, NORTE) == AvisoLugar.ADELANTE
    assert salida_hacia(0.0, SUR) == Mover.Goal.VUELTA
    assert salida_hacia(math.pi / 2, NORTE) == AvisoLugar.DERECHA


def test_ida_y_vuelta_da_lo_mismo():
    for orientacion in (0.0, 1.5, 3.1, -1.6):
        for salida in (AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE, AvisoLugar.DERECHA):
            direccion = direccion_de_salida(orientacion, salida)
            assert salida_hacia(orientacion, direccion) == salida


def test_salida_hacia_un_rumbo_mal_escrito_es_none():
    assert salida_hacia(0.0, 'nrote') is None


# ===== La libreta: anotar un lugar nuevo o reconocer uno repetido =====
# Robot mirando al norte (orientacion 0), como al arrancar.

def test_la_libreta_empieza_vacia():
    assert Libreta().lugares == []


def test_anota_un_lugar_nuevo_con_sus_salidas_en_puntos_cardinales():
    libreta = Libreta()
    hoja, es_nuevo = libreta.anotar('curva', 1.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    assert es_nuevo
    assert hoja.numero == 1
    assert (hoja.x, hoja.y, hoja.tipo) == (1.0, 0.0, 'curva')
    assert [(s.direccion, s.estado) for s in hoja.salidas] == [
        (OESTE, PENDIENTE), (SUR, PROBADA)]   # izquierda y por donde vino


def test_un_callejon_solo_tiene_por_donde_vino():
    hoja, _ = Libreta().anotar('callejon', 0.0, 0.0, 0.0, [])
    assert [(s.direccion, s.estado) for s in hoja.salidas] == [(SUR, PROBADA)]


def test_los_lugares_se_numeran_en_orden():
    libreta = Libreta()
    libreta.anotar('curva', 0.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    hoja, _ = libreta.anotar('curva', 2.0, 0.0, 0.0, [AvisoLugar.DERECHA])
    assert hoja.numero == 2
    assert len(libreta.lugares) == 2


def test_reconoce_un_lugar_al_volver_desde_otro_lado():
    # Una T: salidas al oeste, este y sur. Primero llega desde el sur (mirando al
    # norte); despues desde el oeste, mirando al este (orientacion -pi/2).
    libreta = Libreta()
    primera, _ = libreta.anotar('bifurcacion', 1.0, 1.0, 0.0,
                                [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    otra_vez, es_nuevo = libreta.anotar('bifurcacion', 1.1, 0.95, -math.pi / 2,
                                        [AvisoLugar.ADELANTE, AvisoLugar.DERECHA])
    assert not es_nuevo
    assert otra_vez is primera
    assert len(libreta.lugares) == 1


def test_mismo_lugar_pero_lejos_es_otro():
    libreta = Libreta(margen_m=0.30)
    libreta.anotar('curva', 0.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    _, es_nuevo = libreta.anotar('curva', 0.5, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    assert es_nuevo


def test_cerca_pero_con_otra_forma_es_otro():
    libreta = Libreta()
    libreta.anotar('curva', 0.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    _, es_nuevo = libreta.anotar('curva', 0.1, 0.0, 0.0, [AvisoLugar.DERECHA])
    assert es_nuevo


def test_justo_en_el_margen_es_el_mismo():
    libreta = Libreta(margen_m=0.30)
    libreta.anotar('curva', 0.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    _, es_nuevo = libreta.anotar('curva', 0.30, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    assert not es_nuevo


def test_si_hay_dos_parecidos_elige_el_mas_cercano():
    libreta = Libreta(margen_m=0.30)
    lejos, _ = libreta.anotar('curva', 0.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    libreta.lugares.append(Lugar(2, 0.4, 0.0, 'curva', list(lejos.salidas)))  # otro igual
    hoja, _ = libreta.anotar('curva', 0.35, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    assert hoja.numero == 2


def test_reconocido_con_un_solo_parecido_es_sin_dudas():
    libreta = Libreta(margen_m=0.30)
    libreta.anotar('curva', 0.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    _, es_nuevo = libreta.anotar('curva', 0.2, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    assert not es_nuevo and libreta.reconocido_sin_dudas


def test_con_dos_parecidos_no_es_sin_dudas():
    # para anclar la posicion: si hay dos candidatos no se sabe cual es
    libreta = Libreta(margen_m=0.30)
    lejos, _ = libreta.anotar('curva', 0.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    libreta.lugares.append(Lugar(2, 0.4, 0.0, 'curva', list(lejos.salidas)))
    _, es_nuevo = libreta.anotar('curva', 0.2, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    assert not es_nuevo and not libreta.reconocido_sin_dudas


def test_bifurcacion_vista_como_curva_es_el_mismo_lugar():
    # La primera vez una T {oeste, este, sur}; la segunda, llegando desde el este
    # (mirando al oeste), el detector no ve adelante y avisa curva a la izquierda (sur).
    libreta = Libreta(margen_m=0.30)
    primera, _ = libreta.anotar('bifurcacion', 1.0, 1.0, 0.0,
                                [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    otra_vez, es_nuevo = libreta.anotar('curva', 1.1, 1.0, math.pi / 2, [AvisoLugar.IZQUIERDA])
    assert not es_nuevo and otra_vez is primera
    assert not libreta.reconocido_sin_dudas          # forma distinta: no ancla
    assert {s.direccion for s in primera.salidas} == {OESTE, ESTE, SUR}


def test_curva_vista_despues_como_bifurcacion_suma_la_salida():
    libreta = Libreta(margen_m=0.30)
    curva, _ = libreta.anotar('curva', 1.0, 1.0, 0.0, [AvisoLugar.IZQUIERDA])   # oeste, sur
    hoja, es_nuevo = libreta.anotar('bifurcacion', 1.05, 1.0, 0.0,
                                    [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE])
    assert not es_nuevo and hoja is curva
    assert hoja.tipo == 'bifurcacion'
    nueva = [s for s in hoja.salidas if s.direccion == NORTE]
    assert len(nueva) == 1 and nueva[0].estado == PENDIENTE


def test_callejon_cerca_de_un_lugar_no_se_confunde():
    libreta = Libreta(margen_m=0.30)
    libreta.anotar('bifurcacion', 1.0, 1.0, 0.0, [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    _, es_nuevo = libreta.anotar('callejon', 1.1, 1.0, 0.0, [])
    assert es_nuevo


def test_compatible_sin_la_salida_por_donde_llego_es_otro():
    # el lugar guardado no tiene salida al sur: no pudo haber llegado desde ahi
    libreta = Libreta(margen_m=0.30)
    libreta.lugares.append(Lugar(1, 1.0, 1.0, 'curva', [Salida(NORTE), Salida(ESTE)]))
    _, es_nuevo = libreta.anotar('bifurcacion', 1.0, 1.0, 0.0,
                                 [AvisoLugar.ADELANTE, AvisoLugar.DERECHA])   # vino del sur
    assert es_nuevo


# ===== Tomar una salida y unir los lugares =====

def test_tomar_salida_no_la_marca_probada_hasta_llegar():
    libreta = Libreta()
    hoja, _ = libreta.anotar('bifurcacion', 0.0, 0.0, 0.0,
                             [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    camino = libreta.tomar_salida(0.0, AvisoLugar.IZQUIERDA)
    assert camino.direccion == OESTE
    assert camino.estado == PENDIENTE   # salio, pero todavia no llego a ningun lado
    libreta.anotar('curva', 0.0, 1.0, math.pi / 2, [AvisoLugar.DERECHA])
    assert camino.estado == PROBADA     # llego al lugar siguiente: ahora si
    este = [s for s in hoja.salidas if s.direccion == ESTE][0]
    assert este.estado == PENDIENTE     # la otra sigue sin probar


def test_al_llegar_al_siguiente_quedan_unidos_en_los_dos_sentidos():
    libreta = Libreta()
    a, _ = libreta.anotar('curva', 0.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    libreta.tomar_salida(0.0, AvisoLugar.IZQUIERDA)        # sale hacia el oeste
    # Ahora mira al oeste (pi/2) y llega a B, una curva a la derecha
    b, _ = libreta.anotar('curva', -1.0, 0.0, math.pi / 2, [AvisoLugar.DERECHA])
    oeste_de_a = [s for s in a.salidas if s.direccion == OESTE][0]
    este_de_b = [s for s in b.salidas if s.direccion == ESTE][0]   # por donde llego
    assert oeste_de_a.lleva_a == b.numero
    assert este_de_b.lleva_a == a.numero
    assert este_de_b.estado == PROBADA


def test_el_primer_lugar_vino_de_la_largada():
    hoja, _ = Libreta().anotar('curva', 0.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    sur = [s for s in hoja.salidas if s.direccion == SUR][0]
    assert sur.lleva_a == LARGADA


def test_tomar_salida_sin_lugar_actual_no_hace_nada():
    assert Libreta().tomar_salida(0.0, AvisoLugar.IZQUIERDA) is None


def test_tomar_una_salida_que_no_existe_no_hace_nada():
    libreta = Libreta()
    libreta.anotar('curva', 0.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    assert libreta.tomar_salida(0.0, AvisoLugar.DERECHA) is None


def test_avisar_el_mismo_lugar_al_salir_no_lo_une_consigo_mismo():
    # Sale de la T por el oeste y a los 3 s el detector la vuelve a avisar (sigue en el
    # cruce, ahora mirando al oeste): la salida oeste NO queda probada hacia si misma.
    libreta = Libreta()
    t, _ = libreta.anotar('bifurcacion', 1.0, 1.0, 0.0,
                          [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA], ahora_s=10.0)
    libreta.tomar_salida(0.0, AvisoLugar.IZQUIERDA, ahora_s=12.0)           # oeste
    hoja, es_nuevo = libreta.anotar('bifurcacion', 1.0, 1.15, math.pi / 2,
                                    [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE], ahora_s=15.0)
    assert hoja is t and not es_nuevo
    assert libreta.sigue_en_el_mismo and not libreta.reconocido_sin_dudas
    oeste = [s for s in t.salidas if s.direccion == OESTE][0]
    assert oeste.estado == PENDIENTE and oeste.lleva_a is None
    assert libreta.saliendo_por is oeste                     # sigue saliendo por ahi


def _seis_y_siete():
    """Como el 07/12: el 6 (T) y el 7 (curva) unidos por un tramo de 5 s, y el robot
    vuelve del 7 hacia el 6 por ese mismo camino."""
    libreta = Libreta()
    seis, _ = libreta.anotar('bifurcacion', 2.85, 0.48, math.pi / 2,
                             [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA], ahora_s=10.0)
    libreta.tomar_salida(math.pi / 2, AvisoLugar.DERECHA, ahora_s=11.0)       # al este
    siete, _ = libreta.anotar('curva', 3.04, -0.41, 0.0,
                              [AvisoLugar.DERECHA], ahora_s=16.0)               # 5 s
    libreta.tomar_salida(0.0, Mover.Goal.VUELTA, ahora_s=20.0)               # vuelve al oeste
    return libreta, seis, siete


def test_al_salir_por_un_camino_conocido_no_llega_enseguida():
    # 1,3 s despues de salir del 7 y a 13 cm, el detector lo vuelve a avisar: sigue en
    # el 7. No es el 6 (antes anclaba 77 cm y despues anotaba el 6 de verdad como nuevo).
    libreta, seis, siete = _seis_y_siete()
    hoja, es_nuevo = libreta.anotar('bifurcacion', 3.07, -0.29, math.pi / 2,
                                    [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE], ahora_s=21.3)
    assert hoja is siete and not es_nuevo
    assert libreta.sigue_en_el_mismo and not libreta.reconocido_sin_dudas
    # y cuando llega de verdad, por el camino es el 6 (no un lugar nuevo)
    hoja, es_nuevo = libreta.anotar('bifurcacion', 2.9, 0.45, math.pi / 2,
                                    [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE], ahora_s=25.0)
    assert hoja is seis and not es_nuevo and not libreta.sigue_en_el_mismo


def test_vuelta_rapida_pero_lejos_del_lugar_si_llega():
    # La ida tuvo una pausa larga (tramo de 25 s): una vuelta de 5 s es menos de la
    # mitad, pero ya esta lejos del 7, asi que llego al 6.
    libreta = Libreta()
    seis, _ = libreta.anotar('bifurcacion', 2.85, 0.48, math.pi / 2,
                             [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA], ahora_s=10.0)
    libreta.tomar_salida(math.pi / 2, AvisoLugar.DERECHA, ahora_s=11.0)
    libreta.anotar('curva', 3.04, -0.41, 0.0, [AvisoLugar.DERECHA], ahora_s=36.0)
    libreta.tomar_salida(0.0, Mover.Goal.VUELTA, ahora_s=40.0)
    hoja, es_nuevo = libreta.anotar('bifurcacion', 2.9, 0.45, math.pi / 2,
                                    [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE], ahora_s=45.0)
    assert hoja is seis and not es_nuevo and not libreta.sigue_en_el_mismo


def test_por_un_camino_conocido_llega_al_lugar_que_ya_sabe():
    # Como la curva 2 de Gazebo: va de 2 a 3, vuelve de 3 por el mismo camino y /odom
    # se corrio 60 cm (mas que el margen) y encima el detector la ve con una salida de mas.
    libreta = Libreta(margen_m=0.30)
    dos, _ = libreta.anotar('curva', 0.0, 1.0, 0.0, [AvisoLugar.IZQUIERDA])      # 2: oeste
    libreta.tomar_salida(0.0, AvisoLugar.IZQUIERDA)                             # al oeste
    tres, _ = libreta.anotar('bifurcacion', -1.0, 1.0, math.pi / 2,
                             [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])          # 3
    libreta.tomar_salida(math.pi / 2, Mover.Goal.VUELTA)                                # vuelve al este
    hoja, es_nuevo = libreta.anotar('bifurcacion', 0.6, 1.0, -math.pi / 2,
                                    [AvisoLugar.DERECHA, AvisoLugar.ADELANTE])    # mal visto
    assert hoja is dos and not es_nuevo
    assert not libreta.reconocido_sin_dudas                  # forma distinta: no ancla
    este = [s for s in tres.salidas if s.direccion == ESTE][0]
    assert este.lleva_a == dos.numero                         # el camino sigue entero


def test_por_el_camino_confia_aunque_no_encaje_y_avisa():
    # Decidido 03/12: el camino manda. Llega muy lejos (odom corrido) y con otra forma:
    # igual es el 2, el camino queda entero y avisa.
    libreta = Libreta(margen_m=0.30)
    dos, _ = libreta.anotar('curva', 0.0, 1.0, 0.0, [AvisoLugar.IZQUIERDA])
    libreta.tomar_salida(0.0, AvisoLugar.IZQUIERDA)
    tres, _ = libreta.anotar('bifurcacion', -1.0, 1.0, math.pi / 2,
                             [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    libreta.tomar_salida(math.pi / 2, Mover.Goal.VUELTA)
    # 11/12: anduvo lo del tramo (1,34 m de 1,0 + 0,5), pero la posicion quedo corrida 1,26 m
    # (antes la llevaba a 3 m: andar 4 m en un tramo de 1 ahora es pasarse, ver abajo)
    otro, es_nuevo = libreta.anotar('curva', -0.4, 2.2, -math.pi / 2, [AvisoLugar.DERECHA])
    assert otro is dos and not es_nuevo
    assert not libreta.reconocido_sin_dudas                  # no ancla la posicion
    este = [s for s in tres.salidas if s.direccion == ESTE][0]
    assert este.lleva_a == dos.numero
    assert 'confio en el camino' in libreta.aviso


def test_volver_de_un_callejon_llega_a_la_curva_que_ya_conocia():
    # Robot real 03/12: pasillo - bifurcacion (derecha) - curva (derecha) - callejon -
    # media vuelta - y anotaba una curva NUEVA en vez de la misma.
    libreta = Libreta(margen_m=0.30)
    libreta.anotar('bifurcacion', 0.0, 1.0, 0.0, [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    libreta.tomar_salida(0.0, AvisoLugar.DERECHA)                       # al este
    curva, _ = libreta.anotar('curva', 1.0, 1.0, -math.pi / 2, [AvisoLugar.DERECHA])
    libreta.tomar_salida(-math.pi / 2, AvisoLugar.DERECHA)              # al sur
    libreta.anotar('callejon', 1.0, 0.2, math.pi, [])
    libreta.tomar_salida(math.pi, Mover.Goal.VUELTA)                    # vuelve al norte
    # odom corrido 70 cm y el detector la ve como bifurcacion
    hoja, es_nuevo = libreta.anotar('bifurcacion', 1.7, 1.0, 0.0,
                                    [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE])
    assert hoja is curva and not es_nuevo
    assert len(libreta.lugares) == 3


def test_rodear_una_isla_marca_probado_el_camino_de_vuelta():
    # A tiene salidas al norte y al oeste. Sale por el norte, rodea la isla y
    # vuelve a A por el oeste: esa salida tiene que quedar probada (no repetir la vuelta).
    libreta = Libreta()
    a, _ = libreta.anotar('bifurcacion', 0.0, 0.0, 0.0,
                          [AvisoLugar.ADELANTE, AvisoLugar.IZQUIERDA])
    libreta.tomar_salida(0.0, AvisoLugar.ADELANTE)                      # norte
    libreta.anotar('curva', 0.0, 1.0, 0.0, [AvisoLugar.IZQUIERDA])      # B
    libreta.tomar_salida(0.0, AvisoLugar.IZQUIERDA)                     # oeste
    libreta.anotar('curva', -1.0, 1.0, math.pi / 2, [AvisoLugar.IZQUIERDA])  # C
    libreta.tomar_salida(math.pi / 2, AvisoLugar.IZQUIERDA)             # sur
    libreta.anotar('curva', -1.0, 0.0, math.pi, [AvisoLugar.IZQUIERDA])  # D
    libreta.tomar_salida(math.pi, AvisoLugar.IZQUIERDA)                 # este
    # Llega a A desde el oeste, mirando al este: ve izquierda = norte, derecha = sur
    # y atras = oeste. Son las mismas salidas de A: es A otra vez.
    otra_vez, es_nuevo = libreta.anotar('bifurcacion', 0.05, 0.0, -math.pi / 2,
                                        [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    assert not es_nuevo and otra_vez is a
    assert all(s.estado == PROBADA for s in a.salidas)
    oeste = [s for s in a.salidas if s.direccion == OESTE][0]
    assert oeste.lleva_a == 4   # D


# ===== La largada (lugar 0) =====

def test_arranca_en_la_largada_saliendo_hacia_el_norte():
    libreta = Libreta()
    assert libreta.actual is libreta.largada
    assert libreta.largada.numero == LARGADA
    assert libreta.saliendo_por is libreta.largada.salidas[0]
    assert libreta.saliendo_por.direccion == NORTE
    assert libreta.lugares == []          # la largada no es un lugar del detector


def test_el_primer_lugar_queda_unido_a_la_largada_con_su_tiempo():
    libreta = Libreta()
    libreta.arrancar(ahora_s=10.0)
    primero, _ = libreta.anotar('curva', 1.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA], ahora_s=14.0)
    sur = [s for s in primero.salidas if s.direccion == SUR][0]
    assert sur.lleva_a == LARGADA and sur.segundos == 4.0
    norte = libreta.largada.salidas[0]
    assert norte.lleva_a == primero.numero and norte.segundos == 4.0


def test_una_curva_cerca_del_arranque_no_se_confunde_con_la_largada():
    libreta = Libreta()
    hoja, es_nuevo = libreta.anotar('curva', 0.05, 0.0, 0.0, [AvisoLugar.IZQUIERDA])
    assert es_nuevo and hoja.numero == 1


def test_ida_y_vuelta_a_la_largada_no_rompe_la_libreta():
    # Arranca mirando al norte y llega al primer lugar: por el sur se va a la largada
    libreta = Libreta()
    libreta.arrancar(ahora_s=0.0)
    primero, _ = libreta.anotar('curva', 1.0, 0.0, 0.0, [AvisoLugar.IZQUIERDA], ahora_s=4.0)
    # Vuelve con el cubo: sale del primer lugar hacia la largada (mirando al sur)
    libreta.tomar_salida(math.pi, AvisoLugar.ADELANTE, ahora_s=50.0)
    # Mapeo avisa que llego a la largada
    assert libreta.llegar_a_la_largada(ahora_s=54.0) is libreta.largada
    assert libreta.actual is libreta.largada
    # Da media vuelta (mirando al sur, "vuelta" es el norte) y vuelve a entrar
    libreta.tomar_salida(math.pi, Mover.Goal.VUELTA, ahora_s=55.0)
    otra_vez, es_nuevo = libreta.anotar(
        'curva', 1.02, 0.0, 0.0, [AvisoLugar.IZQUIERDA], ahora_s=59.0)
    assert not es_nuevo and otra_vez is primero
    sur = [s for s in primero.salidas if s.direccion == SUR][0]
    assert sur.lleva_a == LARGADA
    assert libreta.largada.salidas[0].lleva_a == primero.numero


# ===== Anclar con limite (08/12) =====

def test_ancla_con_una_correccion_chica():
    hoja = SimpleNamespace(x=1.0, y=2.0)
    dx, dy = correccion_de_ancla(hoja, 0.9, 2.15, 0.30)
    assert dx == pytest.approx(0.10) and dy == pytest.approx(-0.15)


def test_no_ancla_un_salto_grande():
    # 15:31:28: "Anclo en el 5: -71, -61 cm"
    hoja = SimpleNamespace(x=3.22, y=1.04)
    assert correccion_de_ancla(hoja, 3.93, 1.65, 0.30) is None


def test_sin_limite_ancla_como_antes():
    hoja = SimpleNamespace(x=3.22, y=1.04)
    dx, dy = correccion_de_ancla(hoja, 3.93, 1.65, 0.0)
    assert dx == pytest.approx(-0.71) and dy == pytest.approx(-0.61)


# ===== El mismo cruce visto de nuevo al salir (08/12 17:03) =====
OESTE_RAD, ESTE_RAD = math.pi / 2, -math.pi / 2


def test_sale_adelante_y_ve_el_mismo_cruce_a_45_cm_no_es_nuevo():
    # volvio al 1 mirando al oeste, salio adelante y a 45 cm vio otra vez la largada
    libreta = Libreta(margen_cruce_m=0.6)
    uno, _ = libreta.anotar('bifurcacion', 1.27, 0.0, OESTE_RAD, ['izquierda', 'adelante'], 0.0)
    libreta.tomar_salida(OESTE_RAD, 'adelante', 0.3)
    hoja, nuevo = libreta.anotar('bifurcacion', 1.27, 0.45, OESTE_RAD,
                                 ['izquierda', 'adelante'], 2.2)
    assert hoja is uno and not nuevo and libreta.sigue_en_el_mismo
    assert len(libreta.lugares) == 1


def test_una_curva_de_verdad_a_44_cm_saliendo_con_un_giro_es_nueva():
    # el 2 de verdad: sale del 1 girando a la derecha (este), curva a 44 cm
    libreta = Libreta(margen_cruce_m=0.6)
    libreta.anotar('bifurcacion', 1.27, 0.0, 0.0, ['izquierda', 'derecha'], 0.0)
    libreta.tomar_salida(0.0, 'derecha', 3.0)
    hoja, nuevo = libreta.anotar('curva', 1.44, -0.41, ESTE_RAD, ['derecha'], 5.5)
    assert nuevo and hoja.numero == 2


def test_sale_girando_de_una_curva_y_la_ve_de_nuevo_a_18_cm_no_es_nuevo():
    # 17:03:31: el 6 a 18 cm del 5 (curva: oeste -> norte)
    libreta = Libreta(margen_cruce_m=0.6)
    cinco, _ = libreta.anotar('curva', 1.27, 0.86, OESTE_RAD, ['derecha'], 0.0)
    libreta.tomar_salida(OESTE_RAD, 'derecha', 4.0)
    hoja, nuevo = libreta.anotar('bifurcacion', 1.31, 1.04, 0.0, ['adelante', 'derecha'], 5.1)
    assert hoja is cinco and not nuevo


def test_el_mismo_cruce_con_una_salida_que_no_tenia_es_nuevo():
    # 16:38: salio del 1 adelante (oeste) y a 40 cm una curva al norte: el 1 no tiene norte
    libreta = Libreta(margen_cruce_m=0.6)
    libreta.anotar('bifurcacion', 1.45, 0.27, OESTE_RAD, ['izquierda', 'adelante'], 0.0)
    libreta.tomar_salida(OESTE_RAD, 'adelante', 0.3)
    _, nuevo = libreta.anotar('curva', 1.45, 0.67, OESTE_RAD, ['derecha'], 1.8)
    assert nuevo


def test_el_mismo_cruce_apagado_como_antes():
    libreta = Libreta()
    libreta.anotar('bifurcacion', 1.27, 0.0, OESTE_RAD, ['izquierda', 'adelante'], 0.0)
    libreta.tomar_salida(OESTE_RAD, 'adelante', 0.3)
    _, nuevo = libreta.anotar('bifurcacion', 1.27, 0.45, OESTE_RAD, ['izquierda', 'adelante'], 2.2)
    assert nuevo


def test_al_anclar_la_llegada_se_corre_igual():
    # llego al 1 en (1.53, -0.02), mapeo anclo -26, +2: la posicion paso a (1.27, 0.00)
    libreta = Libreta(margen_cruce_m=0.6)
    libreta.anotar('bifurcacion', 1.53, -0.02, OESTE_RAD, ['izquierda', 'adelante'], 0.0)
    libreta.corregir_llegada(-0.26, 0.02)
    assert libreta.llegada == pytest.approx((1.27, 0.0))


# --- Otro lugar exacto le gana al camino (09/12 21:32, grabacion_212821) ---

def _once_doce_catorce(x12=0.127, y12=2.586):
    """La libreta como estaba a las 21:31:59: sale del 14 al oeste, que lleva al 11."""
    libreta = Libreta(margen_m=0.30)
    once = Lugar(11, 0.295, 2.233, 'bifurcacion',
                 [Salida(ESTE, PROBADA, 14), Salida(OESTE, PROBADA, 12),
                  Salida(NORTE, PROBADA, 10)])
    doce = Lugar(12, x12, y12, 'curva', [Salida(NORTE, PROBADA, 13), Salida(ESTE, PROBADA, 11)])
    catorce = Lugar(14, 0.05, 1.04, 'curva', [Salida(NORTE, PROBADA, 15), Salida(OESTE, PROBADA, 11)])
    libreta.lugares = [once, doce, catorce]
    libreta.actual = catorce
    libreta.tomar_salida(math.pi / 2, AvisoLugar.ADELANTE)   # mirando al oeste: sale al oeste
    return libreta, once, doce


def test_el_detector_se_salteo_el_11_y_elige_el_12_que_encaja_exacto():
    libreta, once, doce = _once_doce_catorce()
    # aviso real: curva ['derecha'] en (-0.16, 2.69) mirando al oeste = salidas norte y este
    hoja, es_nuevo = libreta.anotar('curva', -0.160, 2.694, math.pi / 2, [AvisoLugar.DERECHA])
    assert hoja is doce and not es_nuevo
    assert not libreta.reconocido_sin_dudas            # no ancla
    assert 'elijo el 12' in libreta.aviso
    # las uniones que ya sabia no se pisan
    assert [s for s in libreta.lugares[2].salidas if s.direccion == OESTE][0].lleva_a == 11
    assert [s for s in doce.salidas if s.direccion == ESTE][0].lleva_a == 11


def test_si_el_otro_esta_a_mas_de_40_cm_confia_en_el_camino():
    libreta, once, doce = _once_doce_catorce(x12=0.127, y12=2.30)   # 12 a ~48 cm
    hoja, _ = libreta.anotar('curva', -0.160, 2.694, math.pi / 2, [AvisoLugar.DERECHA])
    assert hoja is once


def test_si_el_destino_esta_dentro_de_los_30_cm_confia_en_el_camino():
    libreta, once, doce = _once_doce_catorce()
    # el aviso cae a 22 cm del 11 (y a 16 cm del 12): el 11 no esta lejos, gana el camino
    hoja, _ = libreta.anotar('curva', 0.15, 2.40, math.pi / 2, [AvisoLugar.DERECHA])
    assert hoja is once


# --- Metros del tramo: volviendo, menos de la mitad es que no llego (10/12) ---

def _seis_siete_ocho():
    """Como la largada de las 16:06: 6 (bifurcacion) -> 7 (curva) -> 8 (callejon) -> 7."""
    libreta = Libreta(margen_m=0.30)
    seis, _ = libreta.anotar('bifurcacion', 3.19, 0.64, 0.0,
                             [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])       # mirando al norte
    libreta.tomar_salida(0.0, AvisoLugar.DERECHA)                               # al este
    siete, _ = libreta.anotar('curva', 3.29, -0.44, -math.pi / 2, [AvisoLugar.DERECHA])
    libreta.tomar_salida(-math.pi / 2, AvisoLugar.DERECHA)                      # al sur
    libreta.anotar('callejon', 2.22, -0.56, math.pi, [])
    libreta.tomar_salida(math.pi, Mover.Goal.VUELTA)                            # al norte
    otra_vez, _ = libreta.anotar('curva', 3.18, -0.56, 0.0, [AvisoLugar.IZQUIERDA])
    assert otra_vez is siete
    libreta.corregir_llegada(0.11, 0.12)            # mapeo anclo en el 7: +11, +12 cm
    libreta.tomar_salida(0.0, AvisoLugar.IZQUIERDA)                             # al oeste, al 6
    return libreta, seis, siete


def test_el_tramo_guarda_sus_metros():
    libreta, seis, siete = _seis_siete_ocho()
    este = [s for s in seis.salidas if s.direccion == ESTE][0]
    oeste = [s for s in siete.salidas if s.direccion == OESTE][0]
    assert este.metros == pytest.approx(1.085, abs=0.01)
    assert oeste.metros == este.metros               # el mismo tramo, al reves


def test_puerta_falsa_a_los_37_cm_no_es_llegar_al_6():
    # 16:08:18: a los 37 cm de salir del 7 avisa una bifurcacion falsa. Antes: "llegue al 6"
    libreta, seis, siete = _seis_siete_ocho()
    hoja, nuevo = libreta.anotar('bifurcacion', 3.39, -0.07, math.pi / 2,
                                 [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE])
    assert hoja is siete and not nuevo and libreta.sigue_en_el_mismo
    assert 'todavia no llegue' in libreta.aviso
    # sigue y llega al 6 de verdad (16:08:23): lo reconoce sin dudas (antes: un 9 nuevo)
    libreta.aviso = ''
    libreta.tomar_salida(math.pi / 2, AvisoLugar.ADELANTE)
    hoja, nuevo = libreta.anotar('bifurcacion', 3.39, 0.91, math.pi / 2,
                                 [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE])
    assert hoja is seis and not nuevo
    assert libreta.reconocido_sin_dudas
    assert len(libreta.lugares) == 3


def test_sin_metros_usa_la_regla_del_tiempo_como_antes():
    libreta, seis, siete = _seis_siete_ocho()
    for s in siete.salidas:
        s.metros = None
    hoja, _ = libreta.anotar('bifurcacion', 3.39, -0.07, math.pi / 2,
                             [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE])
    assert hoja is seis                               # como el 10/12: "llegue al 6"


def test_tramo_corto_no_se_sabe_y_llega():
    # 10/12 15:04: tramo de 24 cm (salia de un lugar falso pegado al 11). Anduvo 11:
    # falta 13, menos que el margen (30): no se puede saber, llega como antes.
    libreta = Libreta(margen_m=0.30)
    once, _ = libreta.anotar('curva', 0.14, 2.84, math.pi / 2, [AvisoLugar.DERECHA])  # oeste
    libreta.tomar_salida(math.pi / 2, AvisoLugar.DERECHA)                           # al norte
    libreta.anotar('bifurcacion', 0.33, 2.99, 0.0, [AvisoLugar.ADELANTE, AvisoLugar.DERECHA])
    libreta.tomar_salida(0.0, Mover.Goal.VUELTA)                                    # al sur
    hoja, _ = libreta.anotar('curva', 0.33 - 0.11, 2.99, math.pi, [AvisoLugar.IZQUIERDA])
    assert hoja is once


def test_si_se_paso_mucho_del_tramo_y_no_encaja_no_confia_en_el_camino():
    # 11/12 19:40: el detector junto el lugar con la curva siguiente y aviso mucho despues.
    # Una curva a ~1,2 m pasado el 6 (tramo de 1,08 m), con otra forma: no es el 6
    libreta, seis, siete = _seis_siete_ocho()
    hoja, nuevo = libreta.anotar('curva', 3.39, 2.11, math.pi / 2, [AvisoLugar.IZQUIERDA])
    assert hoja is not seis
    assert 'me pase' in libreta.aviso


def test_si_se_paso_poco_sigue_confiando_en_el_camino():
    libreta, seis, siete = _seis_siete_ocho()
    hoja, nuevo = libreta.anotar('curva', 3.39, 1.21, math.pi / 2, [AvisoLugar.IZQUIERDA])
    assert hoja is seis and not nuevo
