from datetime import datetime

from prometeo_navigation import grabacion as g


def test_empieza_al_pasar_a_auto():
    assert g.accion_por_modo('auto', False) == g.EMPEZAR
    assert g.accion_por_modo('auto', True) is None


def test_para_al_terminar():
    assert g.accion_por_modo('terminado', True) == g.PARAR
    assert g.accion_por_modo('terminado', False) is None


def test_manual_no_hace_nada():
    assert g.accion_por_modo('manual', False) is None
    assert g.accion_por_modo('manual', True) is None


def test_reiniciar_corta_la_grabacion():
    assert g.accion_por_relanzador('REINICIANDO', True) == g.PARAR
    assert g.accion_por_relanzador('REINICIANDO', False) is None
    assert g.accion_por_relanzador('CORRIENDO', True) is None


def test_nombre_carpeta():
    assert g.nombre_carpeta(datetime(2026, 12, 3, 14, 5, 9)) == '2026-12-03_14-05-09'


def test_armar_topics_con_y_sin_namespace():
    assert g.armar_topics('prometeo', ['cmd_vel', '/distancias'], ['/rosout']) == \
        ['/prometeo/cmd_vel', '/prometeo/distancias', '/rosout']
    assert g.armar_topics('/', ['cmd_vel'], []) == ['/cmd_vel']


def test_comando_graba_los_topics_en_la_carpeta():
    c = g.comando_grabar('/tmp/x', ['/a', '/b'])
    assert c[:3] == ['ros2', 'bag', 'record']
    assert c[-2:] == ['/a', '/b'] and c[c.index('-o') + 1] == '/tmp/x'
