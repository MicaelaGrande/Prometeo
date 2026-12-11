"""Tests de la receta del agarre contra las grabaciones.

Se corren desde esta carpeta:
    python3 -m pytest -q test_receta_agarre.py
"""
import os

import pytest

import receta_agarre as receta
import tabla_agarres

CARPETA = os.path.dirname(os.path.abspath(__file__))


@pytest.fixture(scope='module')
def filas():
    return tabla_agarres.filas(tabla_agarres.leer_pedidos(CARPETA))


def _agarre(filas, archivo, hora):
    for f in filas:
        if f['archivo'] == archivo and f['hora'] == hora:
            return f
    pytest.skip('no esta la grabacion %s %s' % (archivo, hora))


# Agarres buenos con dato confiable del cubo: la receta tiene que dar
# casi lo mismo que hizo el operador.
@pytest.mark.parametrize('archivo, hora', [
    ('140916', '14:12:26'),   # azul, cubo al centro
    ('212427', '21:26:56'),   # rojo, cubo a la izquierda
])
def test_agarre_bueno_parecido_al_operador(filas, archivo, hora):
    f = _agarre(filas, archivo, hora)
    assert f['res'].startswith('bueno')
    base, hombro, codo = receta.angulos_agarre(f['cubo']['x_m'], f['cubo']['y_m'])
    assert abs(base - f['mov']['base']) <= 4
    assert abs(hombro - f['mov']['hombro']) <= 3
    assert abs(codo - f['mov']['codo']) <= 3


def test_agarre_que_fallo_por_la_base_da_distinto(filas):
    # 15:28: el operador giro la base a 72 con el cubo a -20 grados y fallo
    f = _agarre(filas, '152453', '15:28:42')
    base, _, _ = receta.angulos_agarre(f['cubo']['x_m'], f['cubo']['y_m'])
    assert base - f['mov']['base'] >= 8


def test_agarre_lejos_no_se_intenta(filas):
    # 14:11: cubo a 0,24 m, el operador bajo de mas y fallo
    f = _agarre(filas, '140916', '14:11:04')
    assert receta.angulos_agarre(f['cubo']['x_m'], f['cubo']['y_m']) is None


def test_cubo_al_centro_base_derecha():
    assert receta.angulos_agarre(0.16, 0.0)[0] == receta.BASE_CENTRO


def test_izquierda_sube_la_base_derecha_la_baja():
    izq = receta.angulos_agarre(0.16, 0.05)[0]
    der = receta.angulos_agarre(0.16, -0.05)[0]
    assert izq > receta.BASE_CENTRO > der
    # simetrica
    assert izq - receta.BASE_CENTRO == receta.BASE_CENTRO - der


@pytest.mark.parametrize('y', [1.0, -1.0])
def test_base_dentro_de_los_limites_del_servo(y):
    base = receta.angulos_agarre(0.13, y, ganancia=2.0)[0]
    assert receta.BASE_MIN <= base <= receta.BASE_MAX


@pytest.mark.parametrize('x', [0.05, 0.11, 0.23, 0.5])
def test_fuera_de_distancia_devuelve_none(x):
    assert receta.angulos_agarre(x, 0.0) is None
    assert receta.secuencia_agarre(x, 0.0) is None


def test_secuencia_abre_antes_de_llegar_y_cierra_abajo():
    poses = receta.secuencia_agarre(0.16, 0.03)
    clave = receta.poses_clave(0.16, 0.03)
    bajar, cerrar, subir = _tramos_de(poses, 0.16, 0.03)
    # la pinza ya esta abierta antes de la mitad de la bajada
    mitad = bajar[len(bajar) // 2]
    assert mitad[3] == receta.PINZA_ABIERTA
    # al cerrar el brazo no se mueve: solo la pinza
    for p in cerrar:
        assert p[:3] == clave['abajo_abierta'][:3]
    assert cerrar[-1][3] == receta.PINZA_CERRADA
    # sube con la pinza cerrada y termina en reposo
    for p in subir:
        assert p[3] == receta.PINZA_CERRADA
    assert poses[-1] == list(receta.REPOSO)


@pytest.mark.parametrize('desde, hasta', [
    ([100, 18, 4, 40], [125, 85, 50, 90]),   # bajar a la izquierda
    ([84, 85, 50, 40], [100, 18, 4, 40]),    # subir desde la derecha
])
def test_trayectoria_mueve_todo_el_brazo_a_la_vez(desde, hasta):
    poses = receta.trayectoria(desde, hasta)
    assert poses[-1] == hasta
    n = len(poses)
    for i, p in enumerate(poses, start=1):
        for j in range(3):   # base, hombro, codo
            total = hasta[j] - desde[j]
            if total == 0:
                assert p[j] == desde[j]
                continue
            # cada articulacion lleva el mismo avance que las demas
            avance = (p[j] - desde[j]) / total
            assert abs(avance - i / n) <= 0.5 / abs(total) + 1e-9


def test_trayectoria_no_salta_mas_de_un_paso():
    poses = receta.secuencia_agarre(0.16, -0.05)
    previo = list(receta.REPOSO)
    for p in poses:
        assert max(abs(a - b) for a, b in zip(p, previo)) <= receta.PASO_GRADOS
        previo = p


def test_ninguna_orden_mueve_una_sola_articulacion_si_faltan_otras():
    # en bajar y subir, nunca se mueve solo una articulacion del brazo
    # mientras otra todavia tiene recorrido largo pendiente
    poses = receta.secuencia_agarre(0.15, 0.09)
    bajar, _, subir = _tramos_de(poses, 0.15, 0.09)
    for tramo, inicio in ((bajar, list(receta.REPOSO)), (subir, None)):
        if inicio is None:
            inicio = receta.poses_clave(0.15, 0.09)['abajo_cerrada']
        fin = tramo[-1]
        previo = inicio
        for p in tramo:
            movidas = [j for j in range(3) if p[j] != previo[j]]
            pendientes = [j for j in range(3) if abs(fin[j] - p[j]) >= receta.PASO_GRADOS]
            if len(movidas) == 1:
                assert all(j in movidas for j in pendientes)
            previo = p


def _tramos_de(poses, x, y):
    clave = receta.poses_clave(x, y)
    i_abajo = poses.index(clave['abajo_abierta'])
    i_cerrada = poses.index(clave['abajo_cerrada'])
    return poses[:i_abajo + 1], poses[i_abajo + 1:i_cerrada + 1], poses[i_cerrada + 1:]


def test_secuencia_dentro_de_los_limites():
    for y in (-0.2, -0.05, 0.0, 0.05, 0.2):
        for b, h, c, p in receta.secuencia_agarre(0.16, y):
            assert receta.BASE_MIN <= b <= receta.BASE_MAX
            assert receta.HOMBRO_MIN <= h <= receta.HOMBRO_MAX
            assert receta.CODO_MIN <= c <= receta.CODO_MAX
            assert 30 <= p <= 100


def test_ajuste_con_las_grabaciones_cerca_de_la_receta(filas):
    ganancia, hombro, codo, n, _ = receta.ajustar_desde_grabaciones(filas)
    assert n >= 3
    assert abs(ganancia - receta.GANANCIA_BASE) < 0.1
    assert abs(hombro - receta.HOMBRO) <= 3
    assert abs(codo - receta.CODO) <= 3
