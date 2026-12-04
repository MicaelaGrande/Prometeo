# Pruebas de garra_manual: lo que se le muestra a los operadores y como se leen
# los botones del panel. El nodo en si (la espera) se prueba con el robot.
#
# Se corren desde la carpeta ros/src/prometeo_decision con:
#   python3 -m pytest test/test_garra_manual.py -v
import json

from prometeo_decision.garra_manual import (
    LISTO, NO_PUDE, leer_respuesta, pedido, texto_del_pedido)


def test_agarrar_dice_el_color():
    assert texto_del_pedido('agarrar', 'red') == 'Agarrá el cubo ROJO'


def test_soltar_dice_en_que_parte_de_la_bandeja():
    assert texto_del_pedido('soltar', 'blue') == \
        'Soltá el cubo AZUL en la parte IZQUIERDA de la bandeja'
    assert texto_del_pedido('soltar', 'green') == \
        'Soltá el cubo VERDE en la parte MEDIO de la bandeja'
    assert texto_del_pedido('soltar', 'red') == \
        'Soltá el cubo ROJO en la parte DERECHA de la bandeja'


def test_sin_color_igual_se_entiende():
    assert texto_del_pedido('soltar', '') == 'Soltá el cubo en la bandeja'


def test_pedido_de_soltar_lleva_el_lado():
    p = json.loads(pedido(7, 'soltar', 'red'))
    assert p == {'id': 7, 'accion': 'soltar', 'color': 'red', 'lado': 'derecha',
                 'texto': 'Soltá el cubo ROJO en la parte DERECHA de la bandeja'}


def test_pedido_de_agarrar_no_lleva_lado():
    assert json.loads(pedido(3, 'agarrar', 'green'))['lado'] == ''


def test_sin_nada_pendiente():
    assert json.loads(pedido(3)) == {'id': 3, 'accion': ''}


def test_leer_los_botones():
    assert leer_respuesta('{"id": 4, "resultado": "listo"}') == (4, LISTO)
    assert leer_respuesta('{"id": "4", "resultado": "no_pude"}') == (4, NO_PUDE)


def test_respuestas_que_no_se_entienden():
    for texto in ['', 'listo', '{"id": 4}', '{"resultado": "listo"}',
                  '{"id": 4, "resultado": "quizas"}', '[1, 2]']:
        assert leer_respuesta(texto) is None
