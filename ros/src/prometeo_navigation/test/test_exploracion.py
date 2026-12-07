# Pruebas de Exploracion (exploracion.py). Sin robot y sin simulador.
# Correr con: source install/setup.bash && python3 -m pytest src/prometeo_navigation/test

import math

from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar as AvisoLugar
from prometeo_navigation.exploracion import camino_hacia_pendiente, elegir_salida, exploro_todo
from prometeo_navigation.libreta import Libreta

NORTE, OESTE, SUR, ESTE = 0.0, math.pi / 2, math.pi, -math.pi / 2   # orientaciones


def test_sin_lugar_actual_no_elige():
    libreta = Libreta()
    libreta.actual = None     # al arrancar, el lugar actual es la largada
    assert elegir_salida(libreta, NORTE) is None


def test_elige_una_salida_sin_probar():
    libreta = Libreta()
    libreta.anotar('bifurcacion', 0.0, 0.0, NORTE, [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    assert elegir_salida(libreta, NORTE) == AvisoLugar.DERECHA


def test_con_todo_abierto_prueba_adelante_primero():
    libreta = Libreta()
    libreta.anotar('bifurcacion', 0.0, 0.0, NORTE,
                   [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE, AvisoLugar.DERECHA])
    assert elegir_salida(libreta, NORTE) == AvisoLugar.ADELANTE


def test_no_elige_una_salida_ya_probada():
    libreta = Libreta()
    libreta.anotar('bifurcacion', 0.0, 0.0, NORTE, [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    libreta.tomar_salida(NORTE, AvisoLugar.DERECHA)
    libreta.anotar('curva', 1.0, 0.0, ESTE, [AvisoLugar.IZQUIERDA])   # llego: PROBADA
    libreta.actual = libreta.lugares[0]          # volvio a estar ahi
    assert elegir_salida(libreta, NORTE) == AvisoLugar.IZQUIERDA


def test_si_salio_y_volvio_sin_llegar_a_otro_lugar_la_salida_sigue_pendiente():
    # Por ejemplo: entro a buscar un cubo y volvio. No sabe que hay mas alla.
    libreta = Libreta()
    libreta.anotar('curva', 0.0, 0.0, NORTE, [AvisoLugar.DERECHA])
    libreta.tomar_salida(NORTE, AvisoLugar.DERECHA)
    libreta.saliendo_por = None                  # media vuelta en el tramo
    assert elegir_salida(libreta, NORTE) == AvisoLugar.DERECHA


def test_en_un_callejon_da_media_vuelta_hacia_la_bifurcacion():
    libreta = Libreta()
    libreta.anotar('bifurcacion', 0.0, 0.0, NORTE, [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    libreta.tomar_salida(NORTE, AvisoLugar.DERECHA)                 # al este
    libreta.anotar('callejon', 1.0, 0.0, ESTE, [])
    assert elegir_salida(libreta, ESTE) == Mover.Goal.VUELTA


def test_al_volver_a_la_bifurcacion_prueba_la_otra():
    libreta = Libreta()
    libreta.anotar('bifurcacion', 0.0, 0.0, NORTE, [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    libreta.tomar_salida(NORTE, AvisoLugar.DERECHA)                 # al este
    libreta.anotar('callejon', 1.0, 0.0, ESTE, [])
    libreta.tomar_salida(ESTE, Mover.Goal.VUELTA)                   # vuelve al oeste
    # Llega a la bifurcacion mirando al oeste: ve adelante (oeste) y izquierda (sur)
    libreta.anotar('bifurcacion', 0.05, 0.0, OESTE, [AvisoLugar.ADELANTE, AvisoLugar.IZQUIERDA])
    assert len(libreta.lugares) == 2               # la reconocio
    assert elegir_salida(libreta, OESTE) == AvisoLugar.ADELANTE    # el oeste, sin probar


def test_isla_no_repite_la_vuelta_y_vuelve_al_camino_pendiente():
    # A (0,0) salidas norte y oeste. B (0,1) curva. C (-1,1) es una T con una salida
    # extra al norte que queda pendiente. D (-1,0) curva. Vuelve a A desde el oeste.
    libreta = Libreta()
    libreta.anotar('bifurcacion', 0.0, 0.0, NORTE, [AvisoLugar.ADELANTE, AvisoLugar.IZQUIERDA])
    libreta.tomar_salida(NORTE, AvisoLugar.ADELANTE)
    libreta.anotar('curva', 0.0, 1.0, NORTE, [AvisoLugar.IZQUIERDA])            # B
    libreta.tomar_salida(NORTE, AvisoLugar.IZQUIERDA)
    libreta.anotar('bifurcacion', -1.0, 1.0, OESTE,
                   [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])                 # C: sur y norte
    libreta.tomar_salida(OESTE, AvisoLugar.IZQUIERDA)                           # al sur
    libreta.anotar('curva', -1.0, 0.0, SUR, [AvisoLugar.IZQUIERDA])             # D
    libreta.tomar_salida(SUR, AvisoLugar.IZQUIERDA)                             # al este
    a, es_nuevo = libreta.anotar('bifurcacion', 0.0, 0.0, ESTE,
                                 [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    assert not es_nuevo
    # En A ya probo todo. El lugar con pendientes mas cercano es C (norte sin probar).
    # Por la libreta, A -> D -> C es por el oeste, y A -> B -> C por el norte: los dos a
    # 2 pasos. Elige uno de los dos caminos conocidos, nunca una salida nueva de A.
    eleccion = elegir_salida(libreta, ESTE)
    assert eleccion in (Mover.Goal.VUELTA, AvisoLugar.IZQUIERDA)   # oeste o norte


def test_termina_la_zona_antes_de_volver_a_una_bifurcacion_vieja():
    # Como en Gazebo: V (vieja, cerca) tiene un pendiente; despues rodea una isla y en
    # el camino deja un pendiente en R (reciente). Al volver a la entrada E, aunque V
    # este a menos lugares, va hacia R.
    libreta = Libreta()
    libreta.anotar('bifurcacion', 0.0, 0.0, NORTE, [AvisoLugar.ADELANTE, AvisoLugar.IZQUIERDA])  # V
    libreta.tomar_salida(NORTE, AvisoLugar.ADELANTE)                         # V oeste pendiente
    libreta.anotar('bifurcacion', 0.0, 1.0, NORTE,
                   [AvisoLugar.IZQUIERDA, AvisoLugar.ADELANTE])              # E: oeste y norte
    libreta.tomar_salida(NORTE, AvisoLugar.IZQUIERDA)                        # al oeste
    libreta.anotar('curva', -1.0, 1.0, OESTE, [AvisoLugar.DERECHA])          # B: al norte
    libreta.tomar_salida(OESTE, AvisoLugar.DERECHA)
    libreta.anotar('bifurcacion', -1.0, 2.0, NORTE,
                   [AvisoLugar.ADELANTE, AvisoLugar.DERECHA])                # R: norte y este
    libreta.tomar_salida(NORTE, AvisoLugar.DERECHA)                          # al este (norte queda)
    libreta.anotar('curva', 0.0, 2.0, ESTE, [AvisoLugar.DERECHA])            # C: al sur
    libreta.tomar_salida(ESTE, AvisoLugar.DERECHA)
    e, es_nuevo = libreta.anotar('bifurcacion', 0.0, 1.05, SUR,
                                 [AvisoLugar.DERECHA, AvisoLugar.ADELANTE])  # E desde el norte
    assert not es_nuevo and e.numero == 2
    # V esta a 1 lugar (por el sur); R a 2 (por el oeste via B, o por el norte via C).
    # Elige R: oeste (mirando al sur es la derecha) o norte (media vuelta). Nunca el sur.
    assert elegir_salida(libreta, SUR) in (AvisoLugar.DERECHA, Mover.Goal.VUELTA)


def test_sin_pendientes_se_vuelve_aunque_haya_otra_salida():
    # Curva con todo probado: no sigue de largo, da media vuelta (decidido por Micaela)
    libreta = Libreta()
    libreta.anotar('curva', 0.0, 0.0, NORTE, [AvisoLugar.IZQUIERDA])
    for s in libreta.actual.salidas:
        s.estado = 'probada'
    assert elegir_salida(libreta, NORTE) == Mover.Goal.VUELTA


def test_sin_nada_pendiente_en_toda_la_libreta_da_media_vuelta():
    libreta = Libreta()
    libreta.anotar('curva', 0.0, 0.0, NORTE, [AvisoLugar.IZQUIERDA])
    libreta.tomar_salida(NORTE, AvisoLugar.IZQUIERDA)
    libreta.anotar('callejon', -1.0, 0.0, OESTE, [])
    assert elegir_salida(libreta, OESTE) == Mover.Goal.VUELTA


# ===== Exploro todo (07/12): no queda ninguna salida sin probar -> vuelve solo =====

def test_sin_lugares_no_exploro_todo():
    assert not exploro_todo(Libreta())


def test_con_una_salida_pendiente_no_exploro_todo():
    libreta = Libreta()
    libreta.anotar('bifurcacion', 0.0, 0.0, NORTE, [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    libreta.tomar_salida(NORTE, AvisoLugar.DERECHA)
    libreta.anotar('callejon', 1.0, 0.0, ESTE, [])
    assert not exploro_todo(libreta)              # la izquierda de la bifurcacion falta


def test_probo_todas_las_salidas_exploro_todo():
    # Bifurcacion con dos callejones: va a uno, vuelve, va al otro, vuelve.
    libreta = Libreta()
    libreta.anotar('bifurcacion', 0.0, 0.0, NORTE, [AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA])
    libreta.tomar_salida(NORTE, AvisoLugar.DERECHA)                 # al este
    libreta.anotar('callejon', 1.0, 0.0, ESTE, [])
    libreta.tomar_salida(ESTE, Mover.Goal.VUELTA)
    libreta.anotar('bifurcacion', 0.0, 0.0, OESTE, [AvisoLugar.ADELANTE, AvisoLugar.IZQUIERDA])
    assert not exploro_todo(libreta)
    libreta.tomar_salida(OESTE, AvisoLugar.ADELANTE)                # al oeste
    libreta.anotar('callejon', -1.0, 0.0, OESTE, [])
    libreta.tomar_salida(OESTE, Mover.Goal.VUELTA)
    libreta.anotar('bifurcacion', 0.0, 0.0, ESTE, [AvisoLugar.ADELANTE, AvisoLugar.DERECHA])
    assert exploro_todo(libreta)


# ===== Hacia el pendiente por el camino mas rapido (07/12) =====

def test_va_al_pendiente_por_el_camino_mas_rapido_y_no_el_de_menos_lugares():
    # El mismo dibujo de test_vuelta: de D a A hay dos caminos, directo pero lento
    # (20 s), o por C y B (3 + 3 + 3 s). A tiene el oeste sin probar.
    #        B ─── C
    #        │     │
    #  ini ─ A ─── D ─ (callejon al este)
    libreta = Libreta()
    a, _ = libreta.anotar('bifurcacion', 0.0, 0.0, NORTE,
                          [AvisoLugar.ADELANTE, AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA],
                          ahora_s=0.0)
    libreta.tomar_salida(NORTE, AvisoLugar.DERECHA, ahora_s=0.0)           # este, lento
    d, _ = libreta.anotar('bifurcacion', 2.0, 0.0, ESTE,
                          [AvisoLugar.IZQUIERDA], ahora_s=20.0)            # D: norte
    libreta.tomar_salida(ESTE, AvisoLugar.IZQUIERDA, ahora_s=20.0)         # norte
    libreta.anotar('curva', 2.0, 1.0, NORTE, [AvisoLugar.IZQUIERDA], ahora_s=23.0)  # C
    libreta.tomar_salida(NORTE, AvisoLugar.IZQUIERDA, ahora_s=23.0)        # oeste
    libreta.anotar('curva', 0.0, 1.0, OESTE, [AvisoLugar.IZQUIERDA], ahora_s=26.0)  # B
    libreta.tomar_salida(OESTE, AvisoLugar.IZQUIERDA, ahora_s=26.0)        # sur
    libreta.anotar('bifurcacion', 0.0, 0.05, SUR,
                   [AvisoLugar.ADELANTE, AvisoLugar.IZQUIERDA, AvisoLugar.DERECHA],
                   ahora_s=29.0)                                         # A otra vez
    # Desde A va al este por el tramo lento hasta D
    libreta.tomar_salida(SUR, AvisoLugar.IZQUIERDA, ahora_s=29.0)          # este
    libreta.anotar('bifurcacion', 2.0, 0.0, ESTE, [AvisoLugar.IZQUIERDA], ahora_s=49.0)
    assert libreta.actual is d
    pasos, destino = camino_hacia_pendiente(libreta, d)
    assert destino == 1
    # A (lugar 1) es el unico con pendientes (el oeste): D -> C -> B -> A
    assert [n for n, _ in pasos] == [2, 3, 4]
    assert pasos[0] == (2, 'norte')
    assert elegir_salida(libreta, ESTE) == AvisoLugar.IZQUIERDA           # el norte


def test_sin_pendientes_alcanzables_no_hay_camino():
    libreta = Libreta()
    a, _ = libreta.anotar('curva', 0.0, 0.0, NORTE, [AvisoLugar.IZQUIERDA])
    assert camino_hacia_pendiente(libreta, a) is None
