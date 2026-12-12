# Pruebas de acercarse a la bandeja (bandeja.py, 11/12/2026). Sin robot:
#   python3 -m pytest test/test_bandeja.py -v

import math

from huggin_vision_msgs.msg import Detection
from prometeo_navigation.bandeja import (
    BLOQUEADO, DERECHO, SIGUIENDO, TERMINADO, ULTIMO, AcercarBandeja, ParametrosBandeja,
    bandeja_entera)

INF = math.inf
P = ParametrosBandeja(velocidad=0.06, velocidad_cerca=0.04, cerca_cm=25.0,
                      ganancia_centrar=2.0, giro_max=0.6, confianza=0.5,
                      tiempo_sin_ver_s=1.0, frente_pegado_cm=3.0, extra_cm=1.0,
                      max_derecho_cm=60.0, quieto_s=1.5, movimiento_minimo_cm=1.0)


class Det:
    def __init__(self, kind, color, x_m, y_m, confidence=0.9):
        self.kind, self.color, self.confidence = kind, color, confidence
        self.pose = type('Pose', (), {})()
        self.pose.position = type('Punto', (), {'x': x_m, 'y': y_m})()


def bandeja(x_m, y_m=0.0):
    return [Det(Detection.KIND_BOX, '', x_m, y_m), Det(Detection.KIND_BOX, 'red', x_m, y_m - 0.1)]


def test_usa_la_bandeja_entera_no_la_parte_de_un_color():
    dets = [Det(Detection.KIND_BOX, 'red', 0.5, -0.1), Det(Detection.KIND_BOX, '', 0.5, 0.02)]
    assert bandeja_entera(dets, 0.5).color == ''
    assert bandeja_entera([Det(Detection.KIND_BOX, 'red', 0.5, 0)], 0.5) is None
    assert bandeja_entera([Det(Detection.KIND_CUBE, '', 0.5, 0)], 0.5) is None


def test_se_centra_en_la_bandeja():
    a = AcercarBandeja(P, 0.0)
    avance, giro = a.paso(bandeja(1.0, 0.2), 80.0, 0.0, 0.1)
    assert avance == P.velocidad
    assert giro > 0                        # la bandeja a la izquierda: gira a la izquierda


def test_cerca_va_despacio():
    a = AcercarBandeja(P, 0.0)
    avance, _ = a.paso(bandeja(0.4), 20.0, 0.0, 0.1)
    assert avance == P.velocidad_cerca


def test_recorrido_completo_se_pega_y_avanza_un_cm_mas():
    a = AcercarBandeja(P, 0.0)
    t, cm, frente = 0.0, 0.0, 60.0
    # La ve hasta que el frente marca 30; despues la camara la pierde
    while not a.termino() and t < 60:
        t += 0.1
        dets = bandeja(frente / 100 + 0.2) if frente > 30 else None
        avance, _ = a.paso(dets, frente, cm, t)
        cm += avance * 100 * 0.1
        frente = max(3.0, 60.0 - cm)       # el ultrasonido no baja de 3
    assert a.etapa == TERMINADO
    assert 56.0 <= cm <= 59.0              # 57 cm hasta los 3 de frente, + 1 cm de mas


def test_sin_camara_sigue_derecho():
    a = AcercarBandeja(P, 0.0)
    a.paso(bandeja(0.5), 40.0, 0.0, 0.1)
    avance, giro = a.paso(None, 30.0, 1.0, 1.5)
    assert a.etapa == DERECHO
    assert (avance, giro) == (P.velocidad, 0.0)          # 11/12: lejos, rapido
    avance, _ = a.paso(None, 10.0, 2.0, 1.6)
    assert avance == P.velocidad_cerca                    # cerca, despacio


def test_sin_eco_muy_cerca_cuenta_como_pegado():
    a = AcercarBandeja(P, 0.0)
    a.paso(bandeja(0.3), 6.0, 0.0, 0.1)
    a.paso(None, INF, 0.5, 0.2)
    assert a.etapa == ULTIMO


def test_sin_eco_lejos_no_es_pegado():
    a = AcercarBandeja(P, 0.0)
    a.paso(bandeja(1.2), INF, 0.0, 0.1)
    assert a.etapa == SIGUIENDO


def test_si_las_ruedas_no_avanzan_ya_toco():
    a = AcercarBandeja(P, 0.0)
    a.paso(bandeja(0.3), 10.0, 0.0, 0.1)
    a.paso(None, 10.0, 0.2, 1.0)
    a.paso(None, 10.0, 0.3, 1.7)
    assert a.etapa == TERMINADO
    assert a.avisos


def test_no_la_ve_nunca():
    a = AcercarBandeja(P, 0.0)
    a.paso(None, 80.0, 0.0, 1.0)
    a.paso(None, 80.0, 0.0, 2.5)
    assert a.etapa == BLOQUEADO


def test_a_ciegas_mucho_sin_pegarse():
    a = AcercarBandeja(P, 0.0)
    t, cm = 0.1, 0.0
    a.paso(bandeja(0.5), 40.0, cm, t)
    while not a.termino() and t < 40:
        t += 0.1
        avance, _ = a.paso(None, 40.0, cm, t)
        cm += avance * 100 * 0.1
    assert a.etapa == BLOQUEADO
    assert 'a ciegas' in a.motivo


def test_la_pierde_con_el_frente_a_65_y_igual_llega_a_pegarse():
    # 11/12 14:14: la camara la perdio con el frente a 65 cm y los 60 fijos no alcanzaron
    a = AcercarBandeja(P, 0.0)
    t, cm, frente = 0.0, 0.0, 100.0
    while not a.termino() and t < 60:
        t += 0.1
        dets = bandeja(frente / 100 + 0.2) if frente > 65 else None
        avance, _ = a.paso(dets, frente, cm, t)
        cm += avance * 100 * 0.1
        frente = max(3.0, 100.0 - cm)
    assert a.etapa == TERMINADO


def test_apunta_al_panel_verde_si_lo_ve():
    # 12/12: con la bandeja entera muchas veces encaraba el rojo; el verde es el del medio
    dets = [Det(Detection.KIND_BOX, '', 0.5, 0.05), Det(Detection.KIND_BOX, 'green', 0.5, 0.0),
            Det(Detection.KIND_BOX, 'red', 0.5, -0.1)]
    assert bandeja_entera(dets, 0.5).color == 'green'
