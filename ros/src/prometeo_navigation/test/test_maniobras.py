# Pruebas de las cuentas de /mover (maniobras.py). Sin robot y sin simulador.
# Correr con: source install/setup.bash && python3 -m pytest src/prometeo_navigation/test

import math

from huggin_vision_msgs.msg import Detection
from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar
from prometeo_navigation.maniobras import (
    CON_COSTADO, CON_FRENTE, SIN_CONFIRMAR, Geometria, PosicionLaberinto,
    ancho_pasillo, angulo_por_encoders, cardinal_mas_cercano, como_confirmar,
    costado_esperado, cubo_mas_cercano, desvio_de_cardinal, error_de_giro, es_puerta,
    frente_abierto, frente_en_el_medio_de_la_puerta, frente_para_girar, giro_confirmado,
    avance_hasta_la_garra, giro_de_salida, giro_para_la_garra, giro_terminado, normalizar_angulo, orden_para_acercarse,
    rumbo_objetivo, velocidad_de_giro)

# Las medidas de robot.yaml (30/11)
GEO = Geometria(frente_adelante=14.25, costado_al_costado=7.0, costado_adelante=10.25)
G = math.radians


def cerca(a, b, tol=1e-9):
    return abs(a - b) < tol


# ===== Angulos =====

def test_normalizar_deja_igual_un_angulo_chico():
    assert cerca(normalizar_angulo(1.0), 1.0)


def test_normalizar_da_la_vuelta_pasando_pi():
    assert cerca(normalizar_angulo(math.pi + 0.1), -math.pi + 0.1)


def test_giro_de_salida():
    assert cerca(giro_de_salida(Lugar.IZQUIERDA), G(90))
    assert cerca(giro_de_salida(Lugar.DERECHA), G(-90))
    assert cerca(giro_de_salida(Lugar.ADELANTE), 0.0)
    assert cerca(giro_de_salida(Mover.Goal.VUELTA), math.pi)
    assert giro_de_salida('cualquiera') is None


def test_cardinal_mas_cercano():
    assert cerca(cardinal_mas_cercano(G(8)), 0.0)
    assert cerca(cardinal_mas_cercano(G(80)), G(90))
    assert cerca(cardinal_mas_cercano(G(-100)), G(-90))
    assert cerca(abs(cardinal_mas_cercano(G(175))), math.pi)


def test_desvio_de_cardinal():
    assert cerca(desvio_de_cardinal(G(8)), G(8))
    assert cerca(desvio_de_cardinal(G(85)), G(-5))


def test_rumbo_objetivo_derecho():
    assert cerca(rumbo_objetivo(0.0, Lugar.IZQUIERDA), G(90))
    assert cerca(rumbo_objetivo(0.0, Lugar.DERECHA), G(-90))


def test_rumbo_objetivo_corrige_si_venia_torcido():
    # torcido 8 grados: el objetivo sigue siendo 90, no 98
    assert cerca(rumbo_objetivo(G(8), Lugar.IZQUIERDA), G(90))


def test_adelante_solo_se_endereza():
    # despues de acercarse al cubo quedo mirando a 23 grados: vuelve a 0
    assert cerca(rumbo_objetivo(G(23), Lugar.ADELANTE), 0.0)


def test_rumbo_objetivo_media_vuelta():
    assert cerca(abs(rumbo_objetivo(G(3), Mover.Goal.VUELTA)), math.pi)


def test_rumbo_objetivo_salida_mal_escrita_es_none():
    assert rumbo_objetivo(0.0, 'cualquiera') is None


def test_error_falta_a_la_izquierda():
    assert cerca(error_de_giro(G(90), G(30), 0, G(20)), G(60))


def test_error_negativo_si_se_paso():
    assert cerca(error_de_giro(G(90), G(95), 0, G(20)), G(-5))


def test_error_pasando_por_180():
    # de 170 a -170 faltan 20 a la izquierda, no 340 a la derecha
    assert cerca(error_de_giro(G(-170), G(170), 0, G(20)), G(20))


def test_media_vuelta_respeta_el_sentido_elegido():
    # los dos lados casi empatados: el ruido no lo hace cambiar de lado
    assert error_de_giro(math.pi, G(0.1), +1, G(20)) > 0
    assert error_de_giro(math.pi, G(-0.1), +1, G(20)) > 0
    assert error_de_giro(math.pi, G(0.1), -1, G(20)) < 0


def test_pasado_el_margen_sigue_el_camino_corto():
    # ya giro 30 a la izquierda: faltan 150 por ahi, aunque el sentido diga derecha
    assert cerca(error_de_giro(math.pi, G(30), -1, G(20)), G(150))


def test_giro_terminado_dentro_de_la_tolerancia():
    assert giro_terminado(G(4), G(5))
    assert giro_terminado(G(-4), G(5))
    assert not giro_terminado(G(6), G(5))


def velocidad(error):
    return velocidad_de_giro(error, ganancia=1.5, giro_min=0.4, giro_max=1.2, tolerancia=G(5))


def test_ya_llego_no_gira():
    assert velocidad(G(3)) == 0.0


def test_falta_mucho_gira_al_maximo():
    assert cerca(velocidad(G(90)), 1.2)


def test_se_paso_corrige_para_atras():
    assert velocidad(G(-20)) < 0


def test_falta_poco_no_baja_del_minimo():
    assert cerca(velocidad(G(8)), 0.4)


def test_en_el_medio_es_proporcional():
    assert cerca(velocidad(0.5), 0.75)


def test_encoders_giro_en_el_lugar_a_la_izquierda():
    # izquierda para atras y derecha para adelante: giro a la izquierda
    assert cerca(angulo_por_encoders(-0.1, 0.1, 0.2), 1.0)


def test_encoders_en_recta_no_gira():
    assert cerca(angulo_por_encoders(0.3, 0.3, 0.2), 0.0)


# ===== Geometria del pasillo =====

def test_ancho_pasillo_suma_las_caras():
    assert cerca(ancho_pasillo(12, 14, GEO), 40)


def test_ancho_pasillo_sin_un_costado_es_none():
    assert ancho_pasillo(None, 14, GEO) is None
    assert ancho_pasillo(math.inf, 14, GEO) is None


def test_frente_para_girar():
    # pasillo de 40: el centro a 20 de la pared -> el sensor de adelante a 5,75
    assert cerca(frente_para_girar(40, GEO), 5.75)


def test_medio_de_la_puerta_resta_lo_que_estan_adelante_los_costados():
    assert cerca(frente_en_el_medio_de_la_puerta(80, 40, GEO), 49.75)


def test_medio_de_la_puerta_sin_dato_es_none():
    assert frente_en_el_medio_de_la_puerta(-1, 40, GEO) is None
    assert frente_en_el_medio_de_la_puerta(80, None, GEO) is None


def test_es_puerta_si_tiene_f1():
    assert es_puerta(Lugar(frente_final=40.0))


def test_esquina_no_es_puerta():
    assert not es_puerta(Lugar(frente_final=-1.0))


def test_sin_lugar_no_es_puerta():
    assert not es_puerta(None)


def test_costado_esperado_suma_lo_que_sobresale_de_mas_el_frente():
    assert cerca(costado_esperado(20, GEO), 27.25)


# ===== Confirmar con los ultrasonidos =====

def test_frente_abierto():
    assert frente_abierto(60, 30) is True
    assert frente_abierto(math.inf, 30) is True
    assert frente_abierto(10, 30) is False
    assert frente_abierto(None, 30) is None


def test_como_confirmar():
    assert como_confirmar(Lugar.IZQUIERDA, 10, 30) == CON_COSTADO
    assert como_confirmar(Lugar.IZQUIERDA, 80, 30) == SIN_CONFIRMAR   # puerta
    assert como_confirmar(Mover.Goal.VUELTA, 10, 30) == CON_FRENTE


def confirmado(salida, izq, der, frente, frente_antes=20):
    return giro_confirmado(CON_COSTADO, salida, izq, der, frente, frente_antes,
                           GEO, tolerancia_cm=3, umbral_cm=30)


def test_doblo_a_la_izquierda_la_pared_queda_a_la_derecha():
    assert confirmado(Lugar.IZQUIERDA, izq=13, der=27.25, frente=math.inf)


def test_doblo_a_la_derecha_la_pared_queda_a_la_izquierda():
    assert confirmado(Lugar.DERECHA, izq=27, der=13, frente=math.inf)


def test_el_viejo_esperaba_20_y_eso_ya_no_confirma():
    assert not confirmado(Lugar.IZQUIERDA, izq=13, der=20, frente=math.inf)


def test_si_no_giro_el_costado_coincide_pero_el_frente_no_cambio():
    # en el punto de giro de un pasillo de 40: frente 5,75 y costados 13
    # costado esperado = 5,75 + 7,25 = 13: solo el frente dice que no giro
    assert not confirmado(Lugar.IZQUIERDA, izq=13, der=13, frente=5.75, frente_antes=5.75)


def test_costado_sin_dato_no_se_sabe():
    assert confirmado(Lugar.IZQUIERDA, izq=13, der=None, frente=math.inf) is None


def test_media_vuelta_confirma_con_el_pasillo_adelante():
    assert giro_confirmado(CON_FRENTE, Mover.Goal.VUELTA, 13, 13, 80, 10, GEO, 3, 30)


def test_sin_confirmar_siempre_da_bien():
    assert giro_confirmado(SIN_CONFIRMAR, Lugar.IZQUIERDA, None, None, None, 80, GEO, 3, 30)


# ===== Posicion =====

def test_posicion_arranca_en_cero_mirando_al_norte():
    p = PosicionLaberinto()
    assert (p.x, p.y) == (0.0, 0.0) and cerca(p.orientacion(), 0.0)


def test_avanzar_al_norte_suma_en_x():
    p = PosicionLaberinto()
    p.avanzar(0.5)
    assert cerca(p.x, 0.5) and cerca(p.y, 0.0)


def test_sin_imu_girar_suma_el_giro_pedido():
    p = PosicionLaberinto()
    p.girar(G(90))
    p.avanzar(1.0)
    assert cerca(p.x, 0.0) and cerca(p.y, 1.0)


def test_cuatro_giros_a_la_derecha_vuelven_al_norte():
    p = PosicionLaberinto()
    for _ in range(4):
        p.girar(G(-90))
    assert cerca(p.orientacion(), 0.0)


def test_con_imu_toma_el_cardinal_mas_cercano():
    p = PosicionLaberinto()
    aviso = p.fijar_rumbo(G(87), desvio_max=G(20))
    assert cerca(p.orientacion(), G(90)) and not aviso


def test_con_imu_lejos_de_un_cardinal_avisa():
    p = PosicionLaberinto()
    aviso = p.fijar_rumbo(G(50), desvio_max=G(20))
    assert aviso and cerca(p.orientacion(), G(90))


def test_poner_corrige_la_posicion():
    p = PosicionLaberinto()
    p.avanzar(3.0)
    p.poner(2.0, -1.0, G(-90))
    assert (p.x, p.y) == (2.0, -1.0) and cerca(p.orientacion(), G(-90))


# ===== El cubo =====

class Det:
    """Una deteccion de mentira, con lo que usa cubo_mas_cercano."""

    def __init__(self, kind, color, x, y=0.0, confidence=0.9):
        self.kind, self.color, self.confidence = kind, color, confidence
        self.pose = type('Pose', (), {})()
        self.pose.position = type('Punto', (), {'x': x, 'y': y})()


CUBO, FLECHA = Detection.KIND_CUBE, Detection.KIND_ARROW


def test_un_solo_cubo_es_ese():
    assert cubo_mas_cercano([Det(CUBO, 'red', 0.5), Det(FLECHA, 'red', 0.2)], 0.6).color == 'red'


def test_mas_cercano_es_la_distancia_real():
    # 30 adelante pero 50 al costado (58 de verdad) contra 35 derecho adelante
    cubos = [Det(CUBO, 'red', 0.30, 0.50), Det(CUBO, 'blue', 0.35, 0.0)]
    assert cubo_mas_cercano(cubos, 0.6).color == 'blue'


def test_cubo_de_un_color():
    cubos = [Det(CUBO, 'red', 0.5), Det(CUBO, 'blue', 0.3)]
    assert cubo_mas_cercano(cubos, 0.6, 'red').color == 'red'


def test_cubo_con_poca_confianza_no_cuenta():
    assert cubo_mas_cercano([Det(CUBO, 'red', 0.3, confidence=0.4)], 0.6) is None


def acercarse(x, y):
    return orden_para_acercarse(x, y, distancia_final=0.10, velocidad=0.08,
                                velocidad_min=0.03, ganancia_giro=2.0, giro_max=0.6,
                                frenar_desde=0.15, angulo_max_avanzando=G(30))


def test_lejos_y_derecho_avanza_a_velocidad_normal():
    avance, giro, llego = acercarse(0.6, 0.0)
    assert cerca(avance, 0.08) and cerca(giro, 0.0) and not llego


def test_cerca_va_mas_lento_sin_bajar_del_minimo():
    assert acercarse(0.15, 0.0)[0] < 0.08
    assert cerca(acercarse(0.101, 0.0)[0], 0.03)


def test_cubo_muy_de_costado_gira_sin_avanzar():
    avance, giro, llego = acercarse(0.3, 0.3)   # 45 grados
    assert avance == 0.0 and giro > 0 and not llego


def test_a_la_distancia_final_llego():
    assert acercarse(0.10, 0.0) == (0.0, 0.0, True)


# ===== Alinear el cubo con la garra (valores provisorios de robot.yaml) =====

def test_cubo_derecho_gira_un_poquito_a_la_derecha():
    assert cerca(giro_para_la_garra(40, 0, 5), -math.asin(5 / 40))   # -7,2 grados
    assert cerca(math.degrees(giro_para_la_garra(40, 0, 5)), -7.18, tol=0.01)


def test_cubo_ya_un_poco_a_la_izquierda_gira_menos():
    assert abs(giro_para_la_garra(40, 3, 5)) < abs(giro_para_la_garra(40, 0, 5))


def test_cubo_ya_en_la_linea_de_la_garra_casi_no_gira():
    # a 40 de distancia y visto con el angulo justo: no hay que girar
    angulo = math.asin(5 / 40)
    assert cerca(giro_para_la_garra(40 * math.cos(angulo), 40 * math.sin(angulo), 5), 0.0)


def test_despues_del_giro_el_cubo_queda_en_la_linea_de_la_garra():
    x, y = 38.0, -4.0
    giro = giro_para_la_garra(x, y, 5)
    # el cubo visto desde el robot ya girado
    x2 = x * math.cos(-giro) - y * math.sin(-giro)
    y2 = x * math.sin(-giro) + y * math.cos(-giro)
    assert cerca(y2, 5, tol=1e-6)
    assert cerca(x2 - 18, avance_hasta_la_garra(x, y, 5, 18), tol=1e-6)


def test_avance_hasta_la_garra():
    assert cerca(avance_hasta_la_garra(40, 0, 5, 18), math.sqrt(40 ** 2 - 25) - 18)   # 21,7


def test_cubo_mas_cerca_que_donde_agarra_retrocede():
    assert avance_hasta_la_garra(15, 0, 5, 18) < 0


def test_cubo_mas_cerca_que_la_garra_no_se_puede():
    assert giro_para_la_garra(4, 0, 5) is None
    assert avance_hasta_la_garra(4, 0, 5, 18) is None
