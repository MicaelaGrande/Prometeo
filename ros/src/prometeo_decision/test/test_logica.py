# Pruebas de la logica de Decision. pytest corre cada funcion que empieza con test_.
# assert significa "esto tiene que ser verdad": si no lo es, la prueba falla.
#
# Se corren desde la carpeta ros/src/prometeo_decision con:
#   python3 -m pytest test/test_logica.py -v

from types import SimpleNamespace

from prometeo_decision.logica import (
    ACERCANDO, ACERCARSE, AGARRAR, BIFURCACION, BUSCANDO_COLOR, CALLEJON, CURVA,
    DERECHA, Decision, EXPLORAR, IR_A_SALIDA, IZQUIERDA, ADELANTE,
    MAXIMO_DE_INTENTOS, RETOMAR, SEGUIR, SIGUIENDO, TERMINADO, VOLVER, VOLVIENDO,
    VOLVIENDO_SIN_CUBO, SOLTANDO, SOLTAR, MAXIMO_DE_INTENTOS_SOLTAR,
    LADO_EN_LA_BANDEJA,
)


# --- Ayudas: arman detecciones "de mentira", como las que manda la camara ---

def flecha(color, direccion='left', largo='normal', confianza=0.9):
    return SimpleNamespace(kind='arrow', color=color, direction=direccion,
                           length_class=largo, confidence=confianza)


def cubo(color, confianza=0.9, x=0.4, y=0.0):
    # x: cuanto adelante del robot, y: cuanto a la izquierda (metros).
    return SimpleNamespace(kind='cube', color=color, direction='',
                           length_class='', confidence=confianza,
                           pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y)))


def ver_varias(d, detecciones, veces=4):
    """Muestra lo mismo en varias imagenes seguidas, para pasar el filtro.

    4 veces alcanza para las flechas (2 de 3) y para los cubos (4 de 5).

    Devuelve la Orden de la ultima imagen.
    """
    orden = None
    for _ in range(veces):
        orden = d.ver(detecciones)
    return orden


# --- 1. Elegir color ---------------------------------------------------------

def test_la_primera_flecha_elige_el_color():
    d = Decision()
    ver_varias(d, [flecha('red')])

    assert d.color_actual == 'red'
    assert d.estado == SIGUIENDO


def test_una_flecha_dudosa_no_elige_color():
    d = Decision()
    ver_varias(d, [flecha('red', confianza=0.3)])  # menos que confianza_minima (0.6)

    assert d.color_actual is None
    assert d.estado == BUSCANDO_COLOR


def test_una_flecha_en_2_de_4_imagenes_no_alcanza_para_elegir():
    d = Decision()
    d.ver([flecha('green')])
    d.ver([flecha('green')])   # 2 de 2: para seguir alcanzaria, para elegir no
    d.ver([])
    d.ver([])

    assert d.color_actual is None
    assert d.estado == BUSCANDO_COLOR


def test_una_flecha_en_3_de_4_imagenes_elige_el_color():
    d = Decision()
    d.ver([flecha('green')])
    d.ver([flecha('green')])
    d.ver([])                  # una imagen sin verla no la descarta
    d.ver([flecha('green')])

    assert d.color_actual == 'green'


def test_el_filtro_para_elegir_se_puede_cambiar():
    d = Decision(imagenes_elegir=3, minimo_elegir=2)
    d.ver([flecha('green')])
    d.ver([flecha('green')])

    assert d.color_actual == 'green'


def test_con_las_3_flechas_en_la_misma_imagen_desempata_por_rojo():
    d = Decision()
    # La roja va ultima en la lista a proposito: igual tiene que elegirla.
    ver_varias(d, [flecha('blue'), flecha('green'), flecha('red')])

    assert d.color_actual == 'red'


def test_arranca_con_la_primera_flecha_que_ve_aunque_no_sea_roja():
    d = Decision()
    ver_varias(d, [flecha('green')])

    assert d.color_actual == 'green'
    assert d.estado == SIGUIENDO


def test_verde_y_azul_en_la_misma_imagen_desempata_por_verde():
    d = Decision()
    ver_varias(d, [flecha('blue'), flecha('green')])

    assert d.color_actual == 'green'


def test_si_ve_primero_la_azul_se_queda_con_el_azul():
    d = Decision()
    ver_varias(d, [flecha('blue')])
    # Despues aparece la roja: ya eligio, no cambia aunque el rojo desempate primero.
    ver_varias(d, [flecha('red'), flecha('blue')])

    assert d.color_actual == 'blue'


def test_siguiendo_verde_ignora_las_flechas_rojas_y_azules():
    d = Decision()
    ver_varias(d, [flecha('green', 'right')])
    orden = ver_varias(d, [flecha('red', 'left'), flecha('blue', 'left')], veces=6)

    assert orden is None
    assert d.color_actual == 'green'
    assert d.estado == SIGUIENDO
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])
    assert orden.salida == DERECHA   # siguio la verde


def test_despues_de_depositar_el_verde_no_lo_vuelve_a_elegir():
    d = Decision()
    ver_varias(d, [flecha('green')])
    ver_varias(d, [cubo('green')], veces=6)
    d.cubo_agarrado()
    d.cubo_depositado()
    ver_varias(d, [flecha('green')])
    assert d.color_actual is None    # el verde ya esta hecho
    assert d.estado == BUSCANDO_COLOR

    ver_varias(d, [flecha('blue')])
    assert d.color_actual == 'blue'


def test_despues_del_rojo_sigue_el_verde_y_no_el_azul():
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('red')])
    d.cubo_agarrado()
    d.cubo_depositado()
    # Ya deposito el rojo. La azul va primero en la lista a proposito.
    ver_varias(d, [flecha('blue'), flecha('green')])

    assert d.color_actual == 'green'


# --- 2. Ignorar los otros colores -------------------------------------------

def test_siguiendo_rojo_ignora_la_flecha_verde():
    d = Decision()
    ver_varias(d, [flecha('red', 'left')])
    ver_varias(d, [flecha('green', 'right')])

    assert d.color_actual == 'red'  # no cambio de color
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])
    assert orden.salida == IZQUIERDA  # siguio la roja, no la verde


# --- 3. Seguir la flecha en la bifurcacion ----------------------------------

def test_flecha_roja_izquierda_manda_a_la_izquierda():
    d = Decision()
    ver_varias(d, [flecha('red', 'left', 'far')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, ADELANTE])

    assert orden.accion == IR_A_SALIDA
    assert orden.salida == IZQUIERDA
    assert orden.length_class == 'far'  # le pasa el largo a Navegacion


def test_flecha_para_arriba_manda_derecho():
    d = Decision()
    ver_varias(d, [flecha('red', 'up')])
    orden = d.llegar_a_lugar(BIFURCACION, [ADELANTE, DERECHA])

    assert orden.salida == ADELANTE


# --- 4. Cuando decide Exploracion -------------------------------------------

def test_bifurcacion_sin_flecha_de_mi_color_pide_explorar():
    d = Decision()
    ver_varias(d, [flecha('red')])
    d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, ADELANTE])  # usa la flecha roja
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, ADELANTE])  # ya no hay flecha

    assert orden.accion == EXPLORAR


def test_flecha_sin_direccion_clara_pide_explorar():
    d = Decision()
    ver_varias(d, [flecha('red', 'UNK')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])

    assert orden.accion == EXPLORAR


def test_callejon_pide_explorar():
    d = Decision()
    ver_varias(d, [flecha('red')])

    assert d.llegar_a_lugar(CALLEJON, []).accion == EXPLORAR


# --- 4b. Curvas: tambien tienen flecha --------------------------------------

def test_curva_con_su_flecha_dobla_y_pasa_el_largo():
    d = Decision()
    ver_varias(d, [flecha('red', 'left', 'close')])
    orden = d.llegar_a_lugar(CURVA, [IZQUIERDA])

    assert orden.accion == IR_A_SALIDA
    assert orden.salida == IZQUIERDA
    assert orden.length_class == 'close'


def test_curva_sin_flecha_dobla_igual_sin_largo():
    d = Decision()
    orden = d.llegar_a_lugar(CURVA, [DERECHA])   # todavia sin color: no hay flecha

    assert orden.accion == IR_A_SALIDA
    assert orden.salida == DERECHA
    assert orden.length_class is None


def test_curva_con_flecha_para_otro_lado_dobla_por_la_curva_sin_largo():
    d = Decision()
    ver_varias(d, [flecha('red', 'left', 'far')])   # la camara se equivoco
    orden = d.llegar_a_lugar(CURVA, [DERECHA])

    assert orden.salida == DERECHA
    assert orden.length_class is None


def test_la_flecha_de_una_curva_no_se_usa_en_la_bifurcacion_siguiente():
    d = Decision()
    ver_varias(d, [flecha('red', 'left')])
    d.llegar_a_lugar(CURVA, [IZQUIERDA])                       # la usa la curva
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])  # sin flecha nueva

    assert orden.accion == EXPLORAR


def test_la_flecha_se_borra_tambien_en_un_callejon():
    d = Decision()
    ver_varias(d, [flecha('red', 'left')])
    d.llegar_a_lugar(CALLEJON, [])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])

    assert orden.accion == EXPLORAR


# --- 5. Cubos ----------------------------------------------------------------

def test_siguiendo_rojo_ignora_la_flecha_azul():
    d = Decision()
    ver_varias(d, [flecha('red', 'left')])
    orden = ver_varias(d, [flecha('blue', 'right')])

    assert orden is None
    assert d.color_actual == 'red'


def test_ve_el_cubo_rojo_y_se_acerca():
    d = Decision()
    ver_varias(d, [flecha('red')])
    orden = ver_varias(d, [cubo('red')])

    assert orden.accion == ACERCARSE
    assert d.estado == ACERCANDO


def test_llegar_al_cubo_pide_agarrarlo():
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('red')])
    orden = d.llegue_al_cubo()

    assert orden.accion == AGARRAR
    assert d.estado == ACERCANDO   # sigue aca hasta que el brazo confirme


def test_llegar_al_cubo_sin_estar_acercandose_no_hace_nada():
    d = Decision()
    orden = d.llegue_al_cubo()

    assert orden is None
    assert d.estado == BUSCANDO_COLOR


def test_si_no_lo_agarra_lo_intenta_de_nuevo():
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('red')])
    d.llegue_al_cubo()
    orden = d.cubo_no_agarrado()

    assert orden.accion == AGARRAR     # lo vuelve a intentar
    assert d.estado == ACERCANDO       # no vuelve sin el cubo
    assert d.color_actual == 'red'     # sigue con el mismo color

    # Al segundo intento lo agarra y ahi si vuelve.
    assert d.cubo_agarrado().accion == VOLVER


def test_no_agarrado_sin_estar_acercandose_no_hace_nada():
    d = Decision()
    orden = d.cubo_no_agarrado()

    assert orden is None
    assert d.estado == BUSCANDO_COLOR


def test_agarrar_el_cubo_pide_volver():
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('red')])
    d.llegue_al_cubo()
    orden = d.cubo_agarrado()

    assert orden.accion == VOLVER
    assert d.estado == VOLVIENDO
    assert d.color_actual == 'red'   # el color se libera recien al depositar


def test_agarrar_sin_estar_acercandose_no_hace_nada():
    d = Decision()
    orden = d.cubo_agarrado()

    assert orden is None
    assert d.estado == BUSCANDO_COLOR


# --- 6. Agarrar, depositar y terminar ---------------------------------------

def test_depositar_libera_el_color():
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('red')])
    d.cubo_agarrado()
    assert d.estado == VOLVIENDO
    d.cubo_depositado()

    assert d.cubos_faltantes == {'green', 'blue'}
    assert d.color_actual is None
    assert d.estado == BUSCANDO_COLOR


def test_despues_de_los_3_cubos_termina():
    d = Decision()
    for color in ['red', 'green', 'blue']:
        ver_varias(d, [flecha(color)])
        ver_varias(d, [cubo(color)])
        d.cubo_agarrado()
        d.cubo_depositado()

    assert d.cubos_faltantes == set()
    assert d.estado == TERMINADO

# --- 7. Filtro de imagenes repetidas: flechas 2 de 3, cubos 4 de 5 ----------

def test_una_sola_imagen_no_alcanza_para_elegir_color():
    d = Decision()
    d.ver([flecha('red')])

    assert d.color_actual is None
    assert d.estado == BUSCANDO_COLOR


def test_dos_de_tres_imagenes_alcanzan():
    # Ya sigue el rojo: para seguir flechas alcanza con 2 de 3 imagenes.
    d = Decision()
    ver_varias(d, [flecha('red', 'left')])
    d.ver([flecha('red', 'right')])
    d.ver([])                 # en esta imagen la camara no vio nada
    d.ver([flecha('red', 'right')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])

    assert orden.salida == DERECHA


def test_gana_la_direccion_que_mas_se_repite():
    d = Decision()
    ver_varias(d, [flecha('red', 'left')])   # elige el rojo
    d.ver([flecha('red', 'left')])
    d.ver([flecha('red', 'right')])   # la camara se equivoco una vez
    d.ver([flecha('red', 'left')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])

    assert orden.salida == IZQUIERDA


def test_tres_imagenes_de_cubo_no_alcanzan():
    d = Decision()
    ver_varias(d, [flecha('red')])

    assert ver_varias(d, [cubo('red')], veces=3) is None   # 3 veces: todavia no le cree
    assert d.estado == SIGUIENDO
    orden = d.ver([cubo('red')])                           # 4 veces: ahora si
    assert orden.accion == ACERCARSE


def test_cubo_en_4_de_5_imagenes_con_un_hueco_alcanza():
    d = Decision()
    ver_varias(d, [flecha('red')])
    d.ver([cubo('red')])
    d.ver([cubo('red')])
    d.ver([])                 # en esta imagen la camara no lo vio
    d.ver([cubo('red')])
    orden = d.ver([cubo('red')])

    assert orden.accion == ACERCARSE
    assert d.estado == ACERCANDO


def test_cubo_que_aparece_y_desaparece_no_alcanza():
    # Como el fondo azul: se ve en una imagen si y en otra no (3 de 5).
    d = Decision()
    ver_varias(d, [flecha('red')])
    for detecciones in ([cubo('red')], [], [cubo('red')], [], [cubo('red')]):
        orden = d.ver(detecciones)

    assert orden is None
    assert d.estado == SIGUIENDO


def test_una_flecha_vieja_no_cuenta_aunque_se_guarden_5_imagenes():
    d = Decision()
    ver_varias(d, [flecha('red', 'left')])
    # La derecha aparece 2 veces, pero separadas: en las ultimas 3 imagenes
    # esta 1 sola vez, asi que no le cree y queda la izquierda.
    d.ver([flecha('red', 'right')])
    d.ver([])
    d.ver([])
    d.ver([flecha('red', 'right')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])

    assert orden.salida == IZQUIERDA


def test_el_filtro_del_cubo_se_puede_cambiar():
    d = Decision(imagenes_cubo=3, minimo_cubo=2)
    ver_varias(d, [flecha('red')])
    d.ver([cubo('red')])
    orden = d.ver([cubo('red')])

    assert orden.accion == ACERCARSE


# --- 8. Intentos de agarre y abandonar el color ------------------------------

def llegar_al_cubo_rojo():
    """Arma una Decision que siguio el rojo y ya esta frente a su cubo."""
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('red')])
    d.llegue_al_cubo()  # intento 1
    return d


def test_falla_3_veces_y_abandona_el_color():
    d = llegar_al_cubo_rojo()
    assert d.cubo_no_agarrado().accion == AGARRAR  # intento 2
    assert d.cubo_no_agarrado().accion == AGARRAR  # intento 3
    orden = d.cubo_no_agarrado()                   # fallo el 3: abandona

    # No vuelve a la largada: retoma desde el ultimo lugar con el proximo color
    assert orden.accion == RETOMAR
    assert d.estado == BUSCANDO_COLOR
    assert d.color_actual is None
    assert d.cubos_faltantes == {'green', 'blue'}  # el rojo quedo descartado
    assert d.colores_abandonados == {'red'}        # el panel lo muestra abandonado, no listo


def test_despues_de_abandonar_sigue_con_el_verde():
    d = llegar_al_cubo_rojo()
    for _ in range(MAXIMO_DE_INTENTOS):
        d.cubo_no_agarrado()

    ver_varias(d, [flecha('red'), flecha('blue'), flecha('green')])
    assert d.color_actual == 'green'  # el rojo ya no cuenta


def test_con_el_color_nuevo_los_intentos_empiezan_de_cero():
    d = llegar_al_cubo_rojo()
    for _ in range(MAXIMO_DE_INTENTOS):
        d.cubo_no_agarrado()
    ver_varias(d, [flecha('green')])
    ver_varias(d, [cubo('green')])
    d.llegue_al_cubo()

    assert d.cubo_no_agarrado().accion == AGARRAR  # no abandona el verde enseguida


# --- Boton Abandonar del panel -----------------------------------------------

def test_abandonar_frente_al_cubo_retoma_con_el_proximo_color():
    d = llegar_al_cubo_rojo()
    orden = d.abandonar_color()
    assert orden.accion == RETOMAR
    assert d.estado == BUSCANDO_COLOR
    assert d.cubos_faltantes == {'green', 'blue'}


def test_abandonar_despues_de_pedir_volver_tambien_vale():
    # Con la garra a mano (sin_brazo), Decision ya paso a VOLVIENDO
    d = llegar_al_cubo_rojo()
    d.cubo_agarrado()
    assert d.estado == VOLVIENDO
    assert d.abandonar_color().accion == RETOMAR
    assert d.estado == BUSCANDO_COLOR


def test_abandonar_mientras_sigue_las_flechas():
    d = Decision()
    ver_varias(d, [flecha('red')])
    assert d.estado == SIGUIENDO
    assert d.abandonar_color().accion == RETOMAR
    assert 'red' not in d.cubos_faltantes


def test_abandonar_sin_color_no_hace_nada():
    d = Decision()
    assert d.abandonar_color() is None
    assert d.cubos_faltantes == {'red', 'green', 'blue'}


def test_abandonar_el_ultimo_color_vuelve_al_inicio():
    d = Decision()
    d.cubos_faltantes = {'red'}
    ver_varias(d, [flecha('red')])
    assert d.abandonar_color().accion == VOLVER
    assert d.estado == VOLVIENDO_SIN_CUBO


def test_llegar_al_inicio_sin_haber_abandonado_no_hace_nada():
    d = Decision()
    d.llegue_al_inicio()

    assert d.estado == BUSCANDO_COLOR


# --- 9. Falsa alarma: no llego al cubo --------------------------------------

def acercandose_al_cubo_rojo():
    """Arma una Decision que sigue el rojo y se esta acercando a un cubo rojo."""
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('red')])
    return d


def test_no_llegar_al_cubo_vuelve_a_seguir_el_mismo_color():
    d = acercandose_al_cubo_rojo()
    orden = d.no_llegue_al_cubo()

    assert orden.accion == SEGUIR
    assert d.estado == SIGUIENDO
    assert d.color_actual == 'red'


def test_despues_de_una_falsa_alarma_ignora_los_cubos():
    d = acercandose_al_cubo_rojo()
    d.no_llegue_al_cubo()
    orden = ver_varias(d, [cubo('red')], veces=5)

    assert orden is None
    assert d.estado == SIGUIENDO


def test_despues_de_una_falsa_alarma_sigue_mirando_flechas():
    d = acercandose_al_cubo_rojo()
    d.no_llegue_al_cubo()
    ver_varias(d, [flecha('red', 'right')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])

    assert orden.accion == IR_A_SALIDA
    assert orden.salida == DERECHA


def test_en_el_lugar_siguiente_vuelve_a_mirar_los_cubos():
    d = acercandose_al_cubo_rojo()
    d.no_llegue_al_cubo()
    d.llegar_a_lugar(CURVA, [IZQUIERDA])
    orden = ver_varias(d, [cubo('red')])

    assert orden.accion == ACERCARSE
    assert d.estado == ACERCANDO


def test_no_llegar_al_cubo_sin_estar_acercandose_no_hace_nada():
    d = Decision()
    ver_varias(d, [flecha('red')])

    assert d.no_llegue_al_cubo() is None
    assert d.estado == SIGUIENDO


# --- 10. Distancia creible del cubo -----------------------------------------

def test_un_cubo_pegado_a_la_camara_se_ignora():
    # Como el fondo azul: una mancha enorme parece un cubo a 3 cm.
    d = Decision()
    ver_varias(d, [flecha('red')])
    orden = ver_varias(d, [cubo('red', x=0.03)], veces=5)

    assert orden is None
    assert d.estado == SIGUIENDO
    assert d.cubos_descartados == 5


def test_un_cubo_a_2_metros_se_ignora():
    d = Decision()
    ver_varias(d, [flecha('red')])
    orden = ver_varias(d, [cubo('red', x=2.0)], veces=5)

    assert orden is None
    assert d.estado == SIGUIENDO


def test_un_cubo_atras_del_robot_se_ignora():
    d = Decision()
    ver_varias(d, [flecha('red')])
    orden = ver_varias(d, [cubo('red', x=-0.3)], veces=5)

    assert orden is None
    assert d.estado == SIGUIENDO


def test_un_cubo_de_costado_a_40_cm_vale():
    d = Decision()
    ver_varias(d, [flecha('red')])
    orden = ver_varias(d, [cubo('red', x=0.3, y=0.25)])

    assert orden.accion == ACERCARSE
    assert d.cubos_descartados == 0


def test_los_limites_de_distancia_se_pueden_cambiar():
    d = Decision(distancia_max_cubo=3.0)
    ver_varias(d, [flecha('red')])
    orden = ver_varias(d, [cubo('red', x=2.0)])

    assert orden.accion == ACERCARSE


def test_las_flechas_no_se_descartan_por_distancia():
    # Las flechas no traen pose en estas pruebas: si se revisara su
    # distancia, daria error.
    d = Decision()
    ver_varias(d, [flecha('red')])

    assert d.color_actual == 'red'
    assert d.cubos_descartados == 0


# --- 11. Soltar el cubo en el deposito ---------------------------------------

def volviendo_con_el_cubo_rojo():
    """Arma una Decision que agarro el cubo rojo y vuelve al deposito."""
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('red')])
    d.llegue_al_cubo()
    d.cubo_agarrado()
    return d


def test_llegar_al_deposito_pide_soltar():
    d = volviendo_con_el_cubo_rojo()
    orden = d.llegue_al_deposito()

    assert orden.accion == SOLTAR
    assert d.estado == SOLTANDO
    assert d.color_actual == 'red'   # todavia no se libera: falta soltarlo


def test_soltar_el_cubo_libera_el_color():
    d = volviendo_con_el_cubo_rojo()
    d.llegue_al_deposito()
    d.cubo_soltado()

    assert d.cubos_faltantes == {'green', 'blue'}
    assert d.color_actual is None
    assert d.estado == BUSCANDO_COLOR


def test_si_no_lo_suelta_lo_intenta_de_nuevo():
    d = volviendo_con_el_cubo_rojo()
    d.llegue_al_deposito()
    orden = d.cubo_no_soltado()

    assert orden.accion == SOLTAR
    assert d.estado == SOLTANDO
    assert d.intentos_soltar == 2


def test_si_nunca_lo_suelta_igual_sigue_con_el_proximo_color():
    d = volviendo_con_el_cubo_rojo()
    d.llegue_al_deposito()
    for _ in range(MAXIMO_DE_INTENTOS_SOLTAR - 1):
        d.cubo_no_soltado()
    orden = d.cubo_no_soltado()   # ultimo intento fallido: se rinde

    assert orden is None
    assert d.estado == BUSCANDO_COLOR
    assert 'red' not in d.cubos_faltantes


def test_llegar_al_deposito_sin_cubo_no_hace_nada():
    d = Decision()
    ver_varias(d, [flecha('red')])

    assert d.llegue_al_deposito() is None
    assert d.estado == SIGUIENDO


def test_soltado_sin_estar_soltando_no_hace_nada():
    d = volviendo_con_el_cubo_rojo()
    d.cubo_soltado()       # todavia no llego al deposito

    assert d.estado == VOLVIENDO
    assert d.color_actual == 'red'
    assert d.cubo_no_soltado() is None


def test_mientras_suelta_no_mira_la_camara_ni_los_lugares():
    d = volviendo_con_el_cubo_rojo()
    d.llegue_al_deposito()

    assert ver_varias(d, [cubo('red')]) is None
    assert d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA]) is None
    assert d.estado == SOLTANDO


def test_los_3_cubos_soltados_terminan():
    d = Decision()
    for color in ('red', 'green', 'blue'):
        ver_varias(d, [flecha(color)])
        ver_varias(d, [cubo(color)])
        d.llegue_al_cubo()
        d.cubo_agarrado()
        d.llegue_al_deposito()
        d.cubo_soltado()

    assert d.estado == TERMINADO
    assert d.cubos_faltantes == set()


def test_despues_de_soltar_los_intentos_empiezan_de_cero():
    d = volviendo_con_el_cubo_rojo()
    d.llegue_al_deposito()
    d.cubo_no_soltado()
    d.cubo_soltado()
    # Sigue con el verde: llega al cubo y falla una vez al agarrarlo.
    ver_varias(d, [flecha('green')])
    ver_varias(d, [cubo('green')])
    d.llegue_al_cubo()

    assert d.intentos == 1
    assert d.intentos_soltar == 0


# --- 12. La bandeja de deposito: avisarle a Navegacion donde esta su color ----
# La bandeja esta en la partida, pintada de 3 colores: de frente, azul a la
# izquierda, verde en el medio y rojo a la derecha.

def parte_de_bandeja(color, confianza=0.9, x=0.5, y=0.0):
    # Una parte de color de la bandeja, como la publica vision (kind 'box').
    # color '' = la bandeja entera.
    return SimpleNamespace(kind='box', color=color, direction='', length_class='',
                           confidence=confianza,
                           pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y)))


def bandeja_completa(x=0.5):
    """La bandeja vista de frente: la entera y sus 3 partes."""
    return [parte_de_bandeja(''), parte_de_bandeja('blue', x=x, y=0.10),
            parte_de_bandeja('green', x=x, y=0.0), parte_de_bandeja('red', x=x, y=-0.10)]


def ver_bandeja_varias(d, detecciones, veces=3):
    parte = None
    for _ in range(veces):
        parte = d.ver_bandeja(detecciones)
    return parte


def test_volviendo_avisa_donde_esta_la_parte_de_su_color():
    d = volviendo_con_el_cubo_rojo()
    parte = ver_bandeja_varias(d, bandeja_completa())

    assert parte.color == 'red'
    assert parte.lado == 'derecha'
    assert (parte.x, parte.y) == (0.5, -0.10)


def test_cada_color_tiene_su_lado_fijo():
    assert LADO_EN_LA_BANDEJA == {'blue': 'izquierda', 'green': 'medio', 'red': 'derecha'}


def test_la_bandeja_se_cree_recien_repetida():
    d = volviendo_con_el_cubo_rojo()
    assert d.ver_bandeja(bandeja_completa()) is None   # 1 de 3: todavia no
    assert d.ver_bandeja(bandeja_completa()) is None   # 2 de 3
    assert d.ver_bandeja(bandeja_completa()) is not None


def test_si_no_ve_su_color_no_avisa():
    d = volviendo_con_el_cubo_rojo()
    sin_rojo = [p for p in bandeja_completa() if p.color != 'red']
    assert ver_bandeja_varias(d, sin_rojo, veces=5) is None


def test_una_parte_dudosa_no_cuenta():
    d = volviendo_con_el_cubo_rojo()
    assert ver_bandeja_varias(d, [parte_de_bandeja('red', confianza=0.3)]) is None


def test_una_parte_lejisimos_o_atras_no_cuenta():
    d = volviendo_con_el_cubo_rojo()
    assert ver_bandeja_varias(d, [parte_de_bandeja('red', x=2.5)]) is None
    assert ver_bandeja_varias(d, [parte_de_bandeja('red', x=-0.3)]) is None


def test_si_hay_dos_se_queda_con_la_mas_confiable():
    d = volviendo_con_el_cubo_rojo()
    dos = [parte_de_bandeja('red', confianza=0.7, y=0.3),
           parte_de_bandeja('red', confianza=0.95, y=-0.1)]
    assert ver_bandeja_varias(d, dos).y == -0.1


def test_esperando_que_lo_suelten_sigue_avisando():
    d = volviendo_con_el_cubo_rojo()
    d.llegue_al_deposito()
    assert d.estado == SOLTANDO
    assert ver_bandeja_varias(d, bandeja_completa()).lado == 'derecha'


def test_buscando_o_siguiendo_flechas_no_mira_la_bandeja():
    d = Decision()
    assert ver_bandeja_varias(d, bandeja_completa()) is None   # buscando color
    ver_varias(d, [flecha('red')])
    assert ver_bandeja_varias(d, bandeja_completa()) is None   # siguiendo


def test_con_el_proximo_color_avisa_el_lado_nuevo_y_cuenta_de_cero():
    d = volviendo_con_el_cubo_rojo()
    ver_bandeja_varias(d, bandeja_completa())
    d.llegue_al_deposito()
    d.cubo_soltado()

    # Ahora el verde: va a buscarlo, lo agarra y vuelve
    ver_varias(d, [flecha('green')])
    ver_varias(d, [cubo('green')])
    d.llegue_al_cubo()
    d.cubo_agarrado()
    assert d.ver_bandeja(bandeja_completa()) is None   # empieza de cero
    assert ver_bandeja_varias(d, bandeja_completa()).lado == 'medio'


def test_la_bandeja_no_cambia_lo_que_decide():
    """Ver la bandeja mientras sigue flechas no frena ni desvia al robot."""
    d = Decision()
    ver_varias(d, [flecha('red')])
    orden = ver_varias(d, bandeja_completa())
    assert orden is None and d.estado == SIGUIENDO


# --- Aviso repetido del mismo lugar ------------------------------------------
# Al salir de un lugar, el detector a veces lo vuelve a avisar. Decision no tiene
# que decidir dos veces (en la prueba del 4/12 giro dos veces y quedo al reves).

def test_el_aviso_repetido_del_mismo_lugar_se_ignora():
    d = Decision()
    ver_varias(d, [flecha('red', 'right')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.0, y=2.0, ahora_s=100.0)
    assert orden.salida == DERECHA

    # Sale del lugar, ve otra flecha roja y el detector avisa el mismo lugar.
    ver_varias(d, [flecha('red', 'right')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.1, y=2.1, ahora_s=104.0)

    assert orden is None               # no manda girar otra vez
    assert d.avisos_repetidos == 1
    assert d.estado == SIGUIENDO


def test_el_aviso_repetido_borra_la_flecha_que_vio_al_salir():
    d = Decision()
    ver_varias(d, [flecha('red', 'right')])
    d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.0, y=2.0, ahora_s=100.0)
    ver_varias(d, [flecha('red', 'right')])
    d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.0, y=2.0, ahora_s=104.0)

    assert d.flecha_pendiente is None
    # En el proximo lugar (lejos) ya no usa esa flecha: decide Exploracion.
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=3.0, y=2.0, ahora_s=110.0)
    assert orden.accion == EXPLORAR


def test_un_lugar_lejos_no_es_el_mismo():
    d = Decision()
    ver_varias(d, [flecha('red', 'right')])
    d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.0, y=2.0, ahora_s=100.0)
    ver_varias(d, [flecha('red', 'left')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.5, y=2.0, ahora_s=104.0)

    assert orden.salida == IZQUIERDA   # 50 cm: es otro lugar
    assert d.avisos_repetidos == 0


def test_el_mismo_lugar_mucho_despues_vuelve_a_contar():
    # Por ejemplo, volvio de un callejon al mismo cruce: tiene que decidir de nuevo.
    d = Decision()
    ver_varias(d, [flecha('red', 'right')])
    d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.0, y=2.0, ahora_s=100.0)
    ver_varias(d, [flecha('red', 'left')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.0, y=2.0, ahora_s=130.0)

    assert orden.salida == IZQUIERDA


def test_el_aviso_ignorado_no_estira_el_tiempo():
    # Si el aviso repetido renovara la hora, avisos seguidos lo dejarian trabado.
    d = Decision()
    ver_varias(d, [flecha('red', 'right')])
    d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.0, y=2.0, ahora_s=100.0)
    d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.0, y=2.0, ahora_s=110.0)  # ignorado
    ver_varias(d, [flecha('red', 'left')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA], x=1.0, y=2.0, ahora_s=116.0)

    assert orden.salida == IZQUIERDA   # 16 s desde el primero: cuenta


def test_sin_posicion_no_controla_el_aviso_repetido():
    d = Decision()
    ver_varias(d, [flecha('red', 'right')])
    d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])
    ver_varias(d, [flecha('red', 'right')])
    orden = d.llegar_a_lugar(BIFURCACION, [IZQUIERDA, DERECHA])

    assert orden.salida == DERECHA     # como antes


# --- Cubo de otro color que falta: lo aprovecha -------------------------------
# Si mientras sigue un color se cruza con el cubo de otro color que falta, cambia a
# ese color y va a buscarlo. El color que seguia queda pendiente (no abandonado).

def test_siguiendo_rojo_ve_el_cubo_azul_cambia_y_se_acerca():
    d = Decision()
    ver_varias(d, [flecha('red')])
    orden = ver_varias(d, [cubo('blue')])

    assert orden.accion == ACERCARSE
    assert d.color_actual == 'blue'
    assert d.estado == ACERCANDO
    assert 'red' in d.cubos_faltantes          # el rojo sigue pendiente


def test_vale_para_cualquier_color():
    d = Decision()
    ver_varias(d, [flecha('blue')])
    orden = ver_varias(d, [cubo('green')])

    assert orden.accion == ACERCARSE
    assert d.color_actual == 'green'


def test_ve_un_cubo_de_un_color_ya_depositado_y_lo_ignora():
    d = Decision()
    ver_varias(d, [flecha('blue')])
    ver_varias(d, [cubo('blue')], veces=6)
    d.cubo_agarrado()
    d.cubo_depositado()                        # el azul ya esta
    ver_varias(d, [flecha('red')])
    orden = ver_varias(d, [cubo('blue')], veces=6)

    assert orden is None
    assert d.color_actual == 'red'
    assert d.estado == SIGUIENDO


def test_ve_su_cubo_y_otro_a_la_vez_elige_el_suyo():
    d = Decision()
    ver_varias(d, [flecha('green')])
    # El rojo iria primero en el desempate de colores: igual elige el suyo.
    orden = ver_varias(d, [cubo('red'), cubo('green')])

    assert orden.accion == ACERCARSE
    assert d.color_actual == 'green'


def test_dos_cubos_de_otros_colores_desempata_por_rojo_verde_azul():
    d = Decision()
    ver_varias(d, [flecha('blue')])
    d.cubos_faltantes = {'red', 'green', 'blue'}
    orden = ver_varias(d, [cubo('green'), cubo('red')])

    assert orden.accion == ACERCARSE
    assert d.color_actual == 'red'


def test_sin_color_elegido_ve_un_cubo_y_va_directo():
    d = Decision()
    assert d.estado == BUSCANDO_COLOR
    orden = ver_varias(d, [cubo('green')])

    assert orden.accion == ACERCARSE
    assert d.color_actual == 'green'


def test_falsa_alarma_del_cubo_de_otro_color_vuelve_al_rojo():
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('blue')], veces=6)
    orden = d.no_llegue_al_cubo()

    assert orden.accion == SEGUIR
    assert d.color_actual == 'red'             # retoma lo que hacia
    assert d.estado == SIGUIENDO
    assert 'blue' in d.cubos_faltantes         # el azul no cuenta como hecho


def test_falsa_alarma_sin_color_elegido_vuelve_a_buscar_color():
    d = Decision()
    ver_varias(d, [cubo('green')], veces=6)
    orden = d.no_llegue_al_cubo()

    assert orden.accion == SEGUIR
    assert d.color_actual is None
    assert d.estado == BUSCANDO_COLOR


def test_falsa_alarma_de_su_propio_cubo_sigue_con_su_color():
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('red')], veces=6)
    d.no_llegue_al_cubo()

    assert d.color_actual == 'red'
    assert d.estado == SIGUIENDO


def test_despues_de_la_falsa_alarma_ignora_todos_los_cubos_hasta_el_proximo_lugar():
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('blue')], veces=6)
    d.no_llegue_al_cubo()
    assert ver_varias(d, [cubo('blue'), cubo('green')], veces=6) is None

    d.llegar_a_lugar(CURVA, [IZQUIERDA])       # otro pasillo: vuelve a mirarlos
    ver_varias(d, [cubo('blue')])
    assert d.estado == ACERCANDO
    assert d.color_actual == 'blue'


def test_deposita_el_azul_y_el_rojo_sigue_pendiente_sin_abandonar():
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('blue')], veces=6)
    d.cubo_agarrado()
    assert d.estado == VOLVIENDO
    assert d.color_actual == 'blue'            # vuelve al deposito del azul
    d.cubo_depositado()

    assert 'blue' not in d.cubos_faltantes
    assert 'red' in d.cubos_faltantes
    assert 'red' not in d.colores_abandonados
    assert d.estado == BUSCANDO_COLOR
    ver_varias(d, [flecha('red')])
    assert d.color_actual == 'red'             # lo puede elegir de nuevo


def test_si_no_puede_agarrar_el_azul_abandona_el_azul_y_no_el_rojo():
    d = Decision()
    ver_varias(d, [flecha('red')])
    ver_varias(d, [cubo('blue')], veces=6)
    d.llegue_al_cubo()
    for _ in range(MAXIMO_DE_INTENTOS):
        orden = d.cubo_no_agarrado()

    assert orden.accion == RETOMAR
    assert d.colores_abandonados == {'blue'}
    assert 'red' in d.cubos_faltantes
    assert d.estado == BUSCANDO_COLOR
