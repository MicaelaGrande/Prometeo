# Pruebas de acercarse al cubo (acercar.py, opcion B). Sin robot y sin simulador:
# un "mundo de mentira" con un cubo arriba de un cilindro y una camara que no lo ve
# demasiado cerca (zona ciega) ni muy de costado.
# Correr con: source install/setup.bash && python3 -m pytest src/prometeo_navigation/test

import math
import random

from huggin_vision_msgs.msg import Detection
from prometeo_navigation.acercar import (
    ALINEANDO, BLOQUEADO, BUSCANDO, SIGUIENDO, TERMINADO, Acercar, Garra,
    ParametrosAcercar, frente_esperado, parada_del_cubo, rotar, tolerancia_angular)
from prometeo_navigation.giro import ParametrosGiro

G = math.radians
DT = 0.05
INF = math.inf
CUBO = Detection.KIND_CUBE


def parametros(**cambios):
    valores = dict(
        velocidad=0.08, velocidad_min=0.03, velocidad_a_ciegas=0.04, ganancia_centrar=2.0,
        giro_max=0.6, angulo_max_avanzando=G(30), frenar_desde_cm=15.0,
        distancia_para_alinear_cm=18.0, confianza_cubo=0.6, lecturas_cubo=3,
        tiempo_sin_ver_s=1.0, espera_quieto_s=0.3, max_alineaciones=3, max_a_ciegas_cm=8.0,
        giro_busqueda=G(15), retroceso_busqueda_cm=10.0, velocidad_retroceso=0.04,
        costado_minimo_cm=4.0, max_busquedas=2, radio_cilindro_cm=2.0, margen_cilindro_cm=1.0,
        tolerancia_testigo_cm=3.0, frente_parar_cubo_cm=1.0)   # el freno por el frente se prueba aparte
    valores.update(cambios)
    return ParametrosAcercar(**valores)


GARRA = Garra(al_costado_cm=5.0, adelante_cm=18.0, tolerancia_cm=1.5, frente_robot_cm=13.5,
              frente_sensor_cm=14.25)
PG = ParametrosGiro(
    tolerancia=G(5), tolerancia_aceptable=G(15), espera_quieto_s=0.3, max_correcciones=3,
    factor_suave=0.5, ganancia=2.0, giro_min=0.35, giro_max=0.9, margen_media_vuelta=G(20),
    sin_moverse=G(2), sin_moverse_s=0.5, despegue_cm=3.0, velocidad_despegue=0.05,
    tiempo_max_despegue_s=2.0, max_despegues=2, sacudida=G(12), max_sacudidas=2,
    tiempo_max_s=15.0)


class Det:
    def __init__(self, kind, color, x_m, y_m, confidence=0.9):
        self.kind, self.color, self.confidence = kind, color, confidence
        self.pose = type('Pose', (), {})()
        self.pose.position = type('Punto', (), {'x': x_m, 'y': y_m})()


class Mundo:
    """Un cubo (o varios) en el piso del mundo; el robot arranca en (0, 0) mirando a x."""

    def __init__(self, cubos, zona_ciega_cm=21.0, campo=G(23), ruido_cm=0.0, invisible=None):
        self.cubos = cubos                       # [(x, y, color)] en cm
        self.x = self.y = self.rumbo = 0.0
        self.avanzado_cm = 0.0
        self.zona_ciega_cm = zona_ciega_cm
        self.campo = campo
        self.ruido = random.Random(1)
        self.ruido_cm = ruido_cm
        self.invisible = invisible or (lambda t: False)
        self.t = 0.0

    def relativo(self, cx, cy):
        dx, dy = cx - self.x, cy - self.y
        c, s = math.cos(self.rumbo), math.sin(self.rumbo)
        return dx * c + dy * s, -dx * s + dy * c

    def camara(self):
        if self.invisible(self.t):
            return []
        vistos = []
        for cx, cy, color in self.cubos:
            x, y = self.relativo(cx, cy)
            if x < self.zona_ciega_cm or abs(math.atan2(y, x)) > self.campo:
                continue
            ruido = self.ruido.gauss(0, self.ruido_cm) if self.ruido_cm else 0.0
            vistos.append(Det(CUBO, color, (x + ruido) / 100, (y + ruido) / 100))
        return vistos

    def frente(self):
        """El ultrasonido de adelante ve el cilindro si esta en su cono de +-15 grados."""
        mejor = INF
        for cx, cy, _ in self.cubos:
            x, y = self.relativo(cx, cy)
            x -= GARRA.frente_sensor_cm
            if x > 0 and abs(math.atan2(y, x)) <= G(15):
                mejor = min(mejor, math.hypot(x, y) - 2.0)
        return mejor

    def mover(self, avance, giro):
        cm = avance * DT * 100
        self.avanzado_cm += cm
        self.x += cm * math.cos(self.rumbo)
        self.y += cm * math.sin(self.rumbo)
        self.rumbo += giro * DT
        self.t += DT


def correr(a, mundo, segundos=60.0):
    etapas = []
    while not a.termino() and mundo.t < segundos:
        etapas.append(a.etapa)
        orden = a.paso(mundo.rumbo, mundo.camara(), mundo.frente(), INF, INF,
                       mundo.avanzado_cm, mundo.t)
        mundo.mover(*orden)
    return etapas


def acercar(color='red', **kw):
    return Acercar(parametros(**kw), GARRA, PG, color, 0.0, 0.0)


def cubo_en_la_garra(mundo, color='red'):
    for cx, cy, c in mundo.cubos:
        if c == color:
            return mundo.relativo(cx, cy)


# ===== Cuentas =====

def test_parada_donde_agarra_la_garra():
    assert parada_del_cubo(GARRA, parametros()) == 18.0


def test_nunca_tan_cerca_que_choque_el_cilindro():
    corta = Garra(5.0, 14.0, 1.5, 13.5, 14.25)
    assert parada_del_cubo(corta, parametros()) == 13.5 + 2.0 + 1.0


def test_tolerancia_del_giro_sale_de_la_de_la_garra():
    assert math.isclose(math.degrees(tolerancia_angular(GARRA, 15)), 5.74, abs_tol=0.01)
    assert tolerancia_angular(GARRA, 10) > tolerancia_angular(GARRA, 15)


def test_rotar():
    x, y = rotar(10, 0, G(90))      # el robot giro 90 a la izquierda: el punto queda a la derecha
    assert math.isclose(x, 0, abs_tol=1e-9) and math.isclose(y, -10)


def test_frente_esperado_hasta_el_cilindro():
    assert math.isclose(frente_esperado(30, 0, GARRA, parametros()), 30 - 14.25 - 2)


# ===== Acercarse =====

def correr_midiendo_el_giro(a, mundo, segundos=60.0):
    """Como correr(), pero devuelve cuanto giro el robot (grados) en el giro final."""
    rumbo_al_frenar = None
    while not a.termino() and mundo.t < segundos:
        if a.etapa == ALINEANDO and rumbo_al_frenar is None:
            rumbo_al_frenar = mundo.rumbo
        orden = a.paso(mundo.rumbo, mundo.camara(), mundo.frente(), INF, INF,
                       mundo.avanzado_cm, mundo.t)
        mundo.mover(*orden)
    return math.degrees(mundo.rumbo - rumbo_al_frenar)


# 11/12: sin tramo a ciegas. Centra el cubo, frena a 18 cm (lo dice la camara) y gira
# 7 grados a la derecha (la garra esta a la izquierda), ni mas ni menos.

def test_centra_frena_a_18_y_gira_7_grados_a_la_derecha():
    mundo = Mundo([(60.0, 0.0, 'red')], zona_ciega_cm=10.0)
    a = acercar()
    giro = correr_midiendo_el_giro(a, mundo)
    assert a.etapa == TERMINADO
    assert abs(giro - (-7.0)) <= 1.5
    x, y = cubo_en_la_garra(mundo)
    assert abs(math.hypot(x, y) - 18) <= 2.0
    assert 0.5 <= y <= 4.0                  # quedo a la izquierda, del lado de la garra


def test_cubo_de_costado_primero_lo_centra():
    mundo = Mundo([(60.0, 15.0, 'red')], zona_ciega_cm=10.0)
    a = acercar()
    giro = correr_midiendo_el_giro(a, mundo)
    x, y = cubo_en_la_garra(mundo)
    assert a.etapa == TERMINADO and abs(giro + 7.0) <= 1.5
    assert abs(math.hypot(x, y) - 18) <= 2.0 and 0.5 <= y <= 4.0


def test_con_ruido_de_vision_igual_llega():
    mundo = Mundo([(60.0, -8.0, 'red')], zona_ciega_cm=10.0, ruido_cm=1.0)
    a = acercar()
    correr(a, mundo)
    x, y = cubo_en_la_garra(mundo)
    assert a.etapa == TERMINADO and abs(math.hypot(x, y) - 18) <= 3.0


def test_va_al_cubo_del_color_de_las_flechas():
    mundo = Mundo([(40.0, -10.0, 'blue'), (70.0, 10.0, 'red')], zona_ciega_cm=10.0)
    a = acercar(color='red')
    correr(a, mundo)
    x, y = cubo_en_la_garra(mundo, 'red')
    assert a.etapa == TERMINADO and abs(math.hypot(x, y) - 18) <= 2.0


def test_si_lo_pierde_de_cerca_no_avanza_a_ciegas_frena_y_gira():
    # La camara no lo ve a menos de 21 cm: lo pierde cerca y gira ahi, sin avanzar mas
    mundo = Mundo([(60.0, 0.0, 'red')], zona_ciega_cm=21.0)
    a = acercar()
    giro = correr_midiendo_el_giro(a, mundo)
    x, y = cubo_en_la_garra(mundo)
    assert a.etapa == TERMINADO and abs(giro + 7.0) <= 1.5
    assert math.hypot(x, y) >= 17.0         # no se le vino encima
    assert any('de cerca' in t for t in a.avisos)


# ===== Buscar =====

def test_si_vision_falla_un_rato_lo_vuelve_a_encontrar():
    mundo = Mundo([(80.0, 0.0, 'red')], invisible=lambda t: 1.0 < t < 3.0)
    a = acercar()
    etapas = correr(a, mundo)
    assert BUSCANDO in etapas and a.etapa == TERMINADO


def test_se_salio_por_el_costado_gira_hacia_ahi_y_lo_encuentra():
    # el cubo esta a 25 grados a la izquierda: fuera del campo (23) al arrancar
    mundo = Mundo([(60.0 * math.cos(G(25)), 60.0 * math.sin(G(25)), 'red')])
    a = acercar()
    a._cubo = (54.4, 25.4, 0.0, 0.0)       # lo habia visto ahi (Decision pidio acercarse)
    a._posiciones.append(a._cubo)
    correr(a, mundo)
    assert a.etapa == TERMINADO


def test_si_no_lo_encuentra_bloquea():
    mundo = Mundo([])
    a = acercar()
    correr(a, mundo, segundos=120.0)
    assert a.etapa == BLOQUEADO and 'encuentro' in a.motivo


def test_al_buscar_no_retrocede_contra_una_pared():
    mundo = Mundo([])
    a = acercar(max_busquedas=1)
    t = 0.0
    retroceso = 0.0
    while not a.termino() and t < 120.0:
        avance, giro = a.paso(mundo.rumbo, [], INF, 3.0, INF, mundo.avanzado_cm, t)   # izquierda a 3 cm
        retroceso += min(0.0, avance) * DT * 100
        mundo.mover(avance, giro)
        t += DT
    assert retroceso > -1.0      # pegado a la pared: no retrocedio


def test_al_girar_la_camara_gira_para_el_otro_lado_y_sigue_viendo_el_cubo():
    # 11/12: el chasis gira 7 a la derecha y el servo 7 a la izquierda (90 + 7)
    mundo = Mundo([(60.0, 0.0, 'red')], zona_ciega_cm=10.0)
    a = acercar()
    giro = correr_midiendo_el_giro(a, mundo)
    assert a.etapa == TERMINADO
    assert abs(a.servo_camara - (90.0 - giro)) <= 1.0
    assert 95.0 <= a.servo_camara <= 99.0


def test_si_la_camara_lo_ve_mal_de_cerca_frena_con_el_frente_y_no_lo_empuja():
    # 11/12 15:26: la camara lo perdio a 24 cm y siguio empujandolo. Con el frente a 5 cm
    # (el cubo a ~21 del centro) frena y gira
    mundo = Mundo([(60.0, 0.0, 'red')], zona_ciega_cm=25.0)
    a = acercar(frente_parar_cubo_cm=5.0)
    giro = correr_midiendo_el_giro(a, mundo)
    x, y = cubo_en_la_garra(mundo)
    assert a.etapa == TERMINADO and abs(giro + 7.0) <= 1.5
    assert math.hypot(x, y) >= 18.0                  # no se le vino encima
    assert mundo.frente() > 2.0 or math.isinf(mundo.frente())


def test_perdido_de_cerca_frena_enseguida():
    # sin verlo 0,3 s de cerca ya frena (antes seguia 1 s)
    mundo = Mundo([(60.0, 0.0, 'red')], zona_ciega_cm=24.0)
    a = acercar()
    correr(a, mundo)
    x, y = cubo_en_la_garra(mundo)
    assert a.etapa == TERMINADO and math.hypot(x, y) >= 20.0


def test_despues_del_freno_del_frente_se_arrima_3_cm_despacio():
    a = acercar(frente_parar_cubo_cm=5.0, arrimar_cm=3.0)
    a._cubo = (25.0, 0.0, 0.0, 0.0)
    a._posiciones.append(a._cubo)
    t, cm = 0.0, 0.0
    a.paso(0.0, [], 5.0, INF, INF, cm, t)
    while a.etapa != ALINEANDO and t < 10:
        t += DT
        avance, giro = a.paso(0.0, [], 3.0, INF, INF, cm, t)
        assert avance <= a.p.velocidad_a_ciegas and giro == 0.0
        cm += avance * DT * 100
    assert 3.0 <= cm <= 3.5


def test_el_servo_apunta_a_donde_esta_el_cubo():
    a = acercar()
    a._cubo = (60.0 * math.cos(G(20)), 60.0 * math.sin(G(20)), 0.0, 0.0)
    a._posiciones.append(a._cubo)
    a.paso(0.0, [], INF, INF, INF, 0.0, 0.1)
    assert abs(a.servo_camara - 110.0) <= 1.0



def test_sin_giro_fijo_queda_de_frente_al_cubo():
    # 11/12 23:30: con giro_garra_grados 0, al terminar gira el chasis hasta tener el cubo
    # enfrente (el cubo estaba corrido a un costado) y la camara queda derecha
    mundo = Mundo([(60.0, 12.0, 'red')])
    a = acercar(giro_garra_grados=0.0, arrimar_final_cm=2.0)
    correr(a, mundo)
    x, y = cubo_en_la_garra(mundo)
    assert a.etapa == TERMINADO
    assert abs(math.degrees(math.atan2(y, x))) <= 4.0
    assert a.servo_camara == 90.0


def test_de_frente_avanza_solo_lo_que_el_giro_lo_corrio_atras():
    from prometeo_navigation.acercar import ARRIMANDO_FINAL
    a = acercar(giro_garra_grados=0.0, arrimar_final_cm=3.0)
    a._avanzado_antes_del_giro = 10.0
    a._empezar_arrimado_final(8.5, 0.0)          # se corrio 1,5 cm atras: avanza 1,5
    assert a.etapa == ARRIMANDO_FINAL and abs(a._arrimar_hasta - 10.0) < 1e-6
    a = acercar(giro_garra_grados=0.0, arrimar_final_cm=3.0)
    a._avanzado_antes_del_giro = 10.0
    a._empezar_arrimado_final(11.0, 0.0)         # se corrio para adelante: nada
    assert a.etapa == TERMINADO


def test_perdido_de_cerca_sigue_despacio_hasta_el_freno_del_frente():
    # 12/12: el rojo y el azul quedaban 1 cm lejos; ahora sigue hasta que el frente marque
    # frente_parar_cubo_cm y se arrima como el verde (tope de 4 cm con las ruedas)
    from prometeo_navigation.acercar import HASTA_EL_FRENTE
    mundo = Mundo([(60.0, 0.0, 'red')], zona_ciega_cm=21.0)
    a = acercar(hasta_el_frente_max_cm=4.0, frente_parar_cubo_cm=3.0, arrimar_cm=1.5)
    etapas = correr(a, mundo)
    assert HASTA_EL_FRENTE in etapas
    assert any('sigo despacio hasta que el frente' in t for t in a.avisos)
    assert a.etapa == TERMINADO


def test_perdido_de_cerca_no_pasa_del_tope():
    # si el frente nunca marca 3 cm, avanza como mucho el tope y gira
    mundo = Mundo([(60.0, 0.0, 'red')], zona_ciega_cm=21.0)
    a = acercar(hasta_el_frente_max_cm=4.0, frente_parar_cubo_cm=-1.0)
    correr(a, mundo)
    assert any('llegue al tope' in t for t in a.avisos)
    assert a.etapa == TERMINADO


def test_el_retroceso_del_giro_se_mide_desde_el_punto_mas_adelantado():
    # 12/12 rojo: empezo el giro en 10, la inercia lo llevo a 15 y retrocedio a 13: devuelve 2
    from prometeo_navigation.acercar import ARRIMANDO_FINAL
    a = acercar(giro_garra_grados=0.0, arrimar_final_cm=3.0)
    a._avanzado_antes_del_giro = 10.0
    a._avanzado_antes_del_giro = max(a._avanzado_antes_del_giro, 15.0)
    a._empezar_arrimado_final(13.0, 0.0)
    assert a.etapa == ARRIMANDO_FINAL and abs(a._arrimar_hasta - 15.0) < 1e-6


def test_frena_a_8_mide_quieto_y_deja_el_cubo_a_1_cm():
    # 12/12: frena con el frente a 8, se pone de frente, mide quieto y avanza (medida - 1)
    from prometeo_navigation.acercar import MIDIENDO, QUIETO_ANTES
    mundo = Mundo([(60.0, 3.0, 'red')])
    a = acercar(giro_garra_grados=0.0, frente_medir_cubo_cm=8.0, distancia_final_cubo_cm=1.0)
    etapas = correr(a, mundo)
    assert QUIETO_ANTES in etapas and MIDIENDO in etapas
    assert a.etapa == TERMINADO
    assert abs(mundo.frente() - 1.0) <= 1.0
    assert any('cubo a ' in t for t in a.avisos)


def test_usa_la_cuenta_mas_chica_entre_ultrasonido_y_ruedas():
    # 12/12 rojo 01:53: freno con el frente en 7,8, siguio rodando 6,4 y el ultrasonido se
    # trabo en 4,3. Ruedas: 1,4 cm -> avanza 0,4 (no 3,3)
    from prometeo_navigation.acercar import MIDIENDO, ARRIMANDO_FINAL
    a = acercar(giro_garra_grados=0.0, frente_medir_cubo_cm=8.0, distancia_final_cubo_cm=1.0)
    a._ultimo_frente = 7.8
    a._empezar_quieto(100.0, 0.0)
    a._empezar_medir(1.0)
    for k in range(10):
        a._midiendo(4.3, 106.4, 1.4 + 0.05 * k)
    assert a.etapa == ARRIMANDO_FINAL
    assert abs(a._arrimar_hasta - (106.4 + 0.4)) < 0.01


def test_si_el_ultrasonido_lo_ve_cerca_no_avanza():
    # 12/12 02:25: ruedas decian 8,5 (el punto de partida no era el cubo); de frente el
    # ultrasonido marco 2,3: no avanza
    from prometeo_navigation.acercar import ARRIMANDO_FINAL
    a = acercar(giro_garra_grados=0.0, frente_medir_cubo_cm=12.0, distancia_final_cubo_cm=6.0)
    a._ultimo_frente = 11.5
    a._empezar_quieto(100.0, 0.0)
    a._empezar_medir(1.0)
    for k in range(10):
        a._midiendo(2.3, 103.0, 1.4 + 0.05 * k)
    assert a.etapa == TERMINADO
