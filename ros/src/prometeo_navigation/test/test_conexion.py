# Pruebas del vigia de la conexion con la ESP32 (conexion.py). Sin robot y sin simulador.
# Correr con: source install/setup.bash && python3 -m pytest src/prometeo_navigation/test

from prometeo_navigation.conexion import VigiaConexion


def vigia():
    return VigiaConexion(espera_s=0.5, hueco_max_s=0.3, parejo_s=0.5)


def llegan(v, desde, hasta, cada=0.05):
    """Llega un dato cada 'cada' segundos entre desde y hasta. Devuelve la ultima hora."""
    t = desde
    while t <= hasta + 1e-9:
        v.llego(t)
        t += cada
    return t - cada


def test_antes_del_primer_dato_no_esta_desconectada():
    assert not vigia().mirar(10.0)


def test_con_datos_normales_nunca_se_desconecta():
    v = vigia()
    t = 0.0
    while t < 5.0:
        v.llego(t)
        assert not v.mirar(t + 0.2)     # el peor hueco normal del robot real: 0.22 s
        t += 0.2


def test_sin_ningun_dato_medio_segundo_se_desconecta():
    v = vigia()
    llegan(v, 0.0, 1.0)
    assert not v.mirar(1.4)
    assert v.mirar(1.6)


def test_un_dato_suelto_no_alcanza_para_volver():
    # Robot real 03/12 12:49:47: con el wifi malo llegaban de a uno con huecos de segundos
    v = vigia()
    llegan(v, 0.0, 1.0)
    assert v.mirar(2.0)
    v.llego(3.0)
    assert v.mirar(3.05)
    v.llego(5.7)
    assert v.mirar(5.75)


def test_datos_parejos_medio_segundo_vuelve():
    v = vigia()
    llegan(v, 0.0, 1.0)
    assert v.mirar(2.0)
    ultimo = llegan(v, 20.0, 20.3)
    assert v.mirar(ultimo)              # 0.3 s parejos: todavia no
    ultimo = llegan(v, 20.35, 20.55)
    assert not v.mirar(ultimo)          # 0.55 s parejos: volvio


def test_un_hueco_en_la_racha_la_empieza_de_nuevo():
    v = vigia()
    llegan(v, 0.0, 1.0)
    assert v.mirar(2.0)
    llegan(v, 20.0, 20.4)
    ultimo = llegan(v, 20.8, 21.0)      # hueco de 0.4 s: la racha arranca en 20.8
    assert v.mirar(ultimo)
    ultimo = llegan(v, 21.05, 21.35)
    assert not v.mirar(ultimo)


# ===== Cuanto estuvo desconectada (07/12: Mapeo lo resta del tramo) =====

def test_con_datos_normales_no_suma_tiempo_desconectada():
    v = vigia()
    t = 0.0
    while t < 5.0:
        v.llego(t)
        v.mirar(t + 0.1)
        t += 0.2
    assert v.segundos_desconectada == 0.0


def test_suma_desde_el_ultimo_dato_hasta_que_vuelve():
    v = vigia()
    llegan(v, 0.0, 1.0)
    t = 1.0
    while t < 20.0:                     # sin datos de 1 a 20: mira cada 0.05 s
        t += 0.05
        v.mirar(t)
    llegan(v, 20.0, 20.55)              # vuelve a los 20.55 (0.55 s parejos)
    assert not v.mirar(20.55)
    # Frenado desde el ultimo dato (1.0) hasta que volvio (20.55)
    assert abs(v.segundos_desconectada - 19.55) < 0.06


def test_dos_cortes_se_suman():
    v = vigia()
    llegan(v, 0.0, 1.0)
    assert v.mirar(3.0)                 # 2 s
    llegan(v, 3.0, 3.6)
    assert not v.mirar(3.6)             # + 0.6 hasta que vuelve
    llegan(v, 3.65, 5.0)
    assert v.mirar(6.0)                 # 1 s
    llegan(v, 6.0, 6.6)
    assert not v.mirar(6.6)             # + 0.6
    assert abs(v.segundos_desconectada - 4.2) < 0.06


# ===== El angulo despues de un reinicio de la ESP32 =====

from prometeo_navigation.conexion import AnguloTrasReinicio  # noqa: E402


def test_reinicio_sigue_con_el_angulo_de_antes():
    # Robot real 03/12 16:13:05: hueco de 7.4 s y el angulo volvio de -178.9 a 0.0
    a = AnguloTrasReinicio(hueco_s=0.5)
    a.llego(-178.9, 0.0)
    angulo, reinicio = a.llego(0.0, 7.4)
    assert reinicio and abs(angulo + 178.9) < 0.01
    angulo, _ = a.llego(10.0, 7.5)         # despues gira 10 a la izquierda
    assert abs(angulo - (-168.9)) < 0.01


def test_sin_hueco_el_salto_a_cero_es_calibrar_a_proposito():
    a = AnguloTrasReinicio(hueco_s=0.5)
    a.llego(-178.9, 0.0)
    a.llego(0.0, 7.4)                       # reinicio: correccion
    angulo, reinicio = a.llego(0.0, 7.45)   # sigue en 0: nada cambia
    assert not reinicio and abs(angulo + 178.9) < 0.01
    a.llego(-90.0, 8.0)
    angulo, reinicio = a.llego(0.0, 8.05)   # salto a 0 sin hueco: poner a cero
    assert not reinicio and angulo == 0.0


def test_corte_sin_reinicio_no_corrige():
    # Se corto el wifi pero la ESP32 siguio viva: el angulo vuelve donde estaba
    a = AnguloTrasReinicio(hueco_s=0.5)
    a.llego(-90.0, 0.0)
    angulo, reinicio = a.llego(-90.3, 8.0)
    assert not reinicio and abs(angulo + 90.3) < 0.01


def test_reinicio_estando_en_cero_no_hace_falta_corregir():
    a = AnguloTrasReinicio(hueco_s=0.5)
    a.llego(0.4, 0.0)
    angulo, reinicio = a.llego(0.0, 8.0)
    assert not reinicio and angulo == 0.0


def test_dos_reinicios_seguidos():
    a = AnguloTrasReinicio(hueco_s=0.5)
    a.llego(90.0, 0.0)
    a.llego(0.0, 8.0)                       # vale 90
    a.llego(-30.0, 9.0)                     # giro 30 a la derecha: vale 60
    angulo, reinicio = a.llego(0.0, 18.0)   # otro reinicio
    assert reinicio and abs(angulo - 60.0) < 0.01
