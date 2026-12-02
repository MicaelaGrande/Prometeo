# Pruebas del conductor del mover (conductor.py). Sin robot y sin simulador.
# Correr con: source install/setup.bash && python3 -m pytest src/prometeo_navigation/test

import math

from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar

from prometeo_navigation.acercar import Garra, ParametrosAcercar
from prometeo_navigation.acomodar import ParametrosAcomodo
from prometeo_navigation.avanzar import ParametrosAvance
from prometeo_navigation.conductor import (
    ACERCANDO, AVANZANDO, AVISO, ESPERANDO, GIRANDO, QUIETO, REINICIAR_DETECTOR, RESULTADO,
    RETIRANDOSE, SALIDA_TOMADA, Conductor, Entrada)
from prometeo_navigation.giro import ParametrosGiro
from prometeo_navigation.maniobras import Geometria

G = math.radians
DT = 0.05
INF = math.inf
GEO = Geometria(frente_adelante=14.25, costado_al_costado=7.0, costado_adelante=10.25)

PG = ParametrosGiro(
    tolerancia=G(5), tolerancia_aceptable=G(15), espera_quieto_s=0.3, max_correcciones=3,
    factor_suave=0.5, ganancia=2.0, giro_min=0.35, giro_max=0.9, margen_media_vuelta=G(20),
    sin_moverse=G(2), sin_moverse_s=0.5, despegue_cm=3.0, velocidad_despegue=0.05,
    tiempo_max_despegue_s=2.0, max_despegues=2, sacudida=G(12), max_sacudidas=2,
    tiempo_max_s=15.0)
PA = ParametrosAcomodo(
    tolerancia_cm=1.0, velocidad_max=0.04, velocidad_min_inicial=0.02, paso_velocidad=0.005,
    ganancia=0.01, lecturas_mediana=5, espera_quieto_s=0.3, sin_moverse_s=0.5,
    tiempo_max_s=30.0, distancia_parar_cm=3.0, costado_minimo_cm=4.0,
    radio_giro_cm=math.hypot(13.5, 8.0), margen_giro_cm=2.0, angulo_recentrar=G(30),
    max_recentrados=2, umbral_abierto_sin_ancho_cm=40.0)
PV = ParametrosAvance(
    velocidad=0.12, velocidad_min=0.04, distancia_parar_cm=3.0, frenar_sin_ancho_cm=40.0,
    pared_max_firmware_cm=50.0, ganancia_seguir=0.02, ganancia_seguir_d=0.05,
    giro_max_seguir=0.3, lecturas_ancho=10, variacion_ancho_cm=2.0,
    frente_testigo_max_cm=200.0, tramo_testigo_cm=20.0, tolerancia_testigo=0.3,
    ventana_atascado_s=1.0, movimiento_minimo_cm=1.0, despegue_cm=5.0,
    max_intentos_atascado=3)
PC = ParametrosAcercar(
    velocidad=0.08, velocidad_min=0.03, velocidad_a_ciegas=0.04, ganancia_centrar=2.0,
    giro_max=0.6, angulo_max_avanzando=G(30), frenar_desde_cm=15.0,
    distancia_para_alinear_cm=30.0, confianza_cubo=0.6, lecturas_cubo=3,
    tiempo_sin_ver_s=1.0, espera_quieto_s=0.3, max_alineaciones=3, max_a_ciegas_cm=15.0,
    giro_busqueda=G(15), retroceso_busqueda_cm=10.0, velocidad_retroceso=0.04,
    costado_minimo_cm=4.0, max_busquedas=2, radio_cilindro_cm=2.0, margen_cilindro_cm=1.0,
    tolerancia_testigo_cm=3.0)
GARRA = Garra(al_costado_cm=5.0, adelante_cm=18.0, tolerancia_cm=1.5, frente_robot_cm=13.5,
              frente_sensor_cm=14.25)


def conductor():
    return Conductor(GEO, PG, PA, PV, PC, GARRA, separacion_efectiva_cm=21.0,
                     desvio_max_cardinal=G(20))


class Mundo:
    """Pasillo de 40 a lo largo de x, con pared adelante en pared_x. La IMU dice el rumbo."""

    def __init__(self, pared_x=None, rumbo=0.0, izquierda=13.0, derecha=13.0, imu=True):
        self.x, self.rumbo = 0.0, rumbo
        self.pared_x = pared_x
        self.izq, self.der = izquierda, derecha
        self.imu = imu
        self.t = 0.0

    def entrada(self):
        derecho = abs(math.sin(self.rumbo)) < 0.3 and math.cos(self.rumbo) > 0
        frente = (self.pared_x - self.x - GEO.frente_adelante
                  if self.pared_x is not None and derecho else INF)
        return Entrada(izquierda=self.izq, derecha=self.der, frente=frente,
                       imu_grados=math.degrees(self.rumbo) if self.imu else None,
                       imu_lista=self.imu, ruedas=None, detecciones=None, ahora=self.t, dt=DT)

    def mover(self, avance, giro):
        self.x += avance * DT * 100 * math.cos(self.rumbo)
        self.rumbo += giro * DT
        self.t += DT


def correr(c, mundo, segundos=30.0, hasta=None):
    while mundo.t < segundos:
        mundo.mover(*c.paso(mundo.entrada()))
        if hasta and hasta(c):
            return


def resultados(c):
    return [dato for tipo, dato in c.salidas if tipo == RESULTADO]


def esquina():
    lugar = Lugar()
    lugar.tipo, lugar.frente_inicial, lugar.frente_final = Lugar.CURVA, 6.0, -1.0
    return lugar


# ===== La llave =====

def test_quieto_hasta_que_la_llave_pasa_a_auto():
    c = conductor()
    assert c.paso(Mundo().entrada()) == (0.0, 0.0) and c.etapa == QUIETO


def test_en_auto_avanza():
    c = conductor()
    c.cambio_de_modo(auto=True, terminado=False)
    assert c.paso(Mundo().entrada())[0] > 0 and c.etapa == AVANZANDO


def test_estado_para_el_panel():
    c = conductor()
    assert c.estado() == {'etapa': QUIETO, 'paso': None, 'angulo_con': None, 'ancho': None,
                          'objetivo_frente': None}
    c.cambio_de_modo(auto=True, terminado=False)
    c.paso(Mundo().entrada())
    e = c.estado()
    assert e['etapa'] == AVANZANDO and e['paso'] == 'avanzando' and e['angulo_con'] is not None


def test_sin_auto_no_acepta_pedidos():
    assert not conductor().nuevo_pedido(1, Mover.Goal.IR_A_SALIDA, Lugar.IZQUIERDA, '')


def test_terminado_frena_y_cancela():
    c = conductor()
    c.cambio_de_modo(auto=True, terminado=False)
    c.nuevo_pedido(1, Mover.Goal.IR_A_SALIDA, Lugar.IZQUIERDA, '')
    c.cambio_de_modo(auto=False, terminado=True)
    assert c.etapa == QUIETO and (1, Mover.Result.CANCELADA) in resultados(c)


# ===== Lugares y giros =====

def test_llega_un_lugar_y_frena():
    c = conductor()
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    assert c.etapa == ESPERANDO and c.paso(Mundo().entrada()) == (0.0, 0.0)


def test_dobla_a_la_izquierda_en_una_esquina():
    c = conductor()
    mundo = Mundo(pared_x=30.0)
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(7, Mover.Goal.IR_A_SALIDA, Lugar.IZQUIERDA, '')
    correr(c, mundo, hasta=lambda c: resultados(c))
    assert (7, Mover.Result.TERMINADA) in resultados(c)
    assert abs(mundo.rumbo - G(90)) <= G(5)
    tipos = [t for t, _ in c.salidas]
    assert SALIDA_TOMADA in tipos and REINICIAR_DETECTOR in tipos
    assert math.isclose(c.posicion.orientacion(), G(90)) and c.etapa == AVANZANDO


def test_antes_de_doblar_se_acomoda_en_el_punto_de_giro():
    c = conductor()
    mundo = Mundo(pared_x=40.0)      # frente en 25,75: tiene que ir a 5,75
    for _ in range(10):
        c.ancho.medir(13, 13)        # venia por un pasillo de 40
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(1, Mover.Goal.IR_A_SALIDA, Lugar.DERECHA, '')
    correr(c, mundo, hasta=lambda c: c.etapa == GIRANDO)
    assert abs((40.0 - mundo.x - 14.25) - 5.75) <= 1.0


def test_adelante_se_endereza():
    c = conductor()
    mundo = Mundo(rumbo=G(9))
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(1, Mover.Goal.IR_A_SALIDA, Lugar.ADELANTE, '')
    correr(c, mundo, hasta=lambda c: resultados(c))
    assert (1, Mover.Result.TERMINADA) in resultados(c) and abs(mundo.rumbo) <= G(5)


def test_sin_ancho_aprendido_se_acomoda_a_la_distancia_minima_segura():
    c = conductor()
    mundo = Mundo(pared_x=40.0)
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(1, Mover.Goal.IR_A_SALIDA, Lugar.DERECHA, '')
    correr(c, mundo, hasta=lambda c: c.etapa == GIRANDO)
    minimo = math.hypot(13.5, 8.0) + 2.0 - 14.25          # ~3,4
    assert abs((40.0 - mundo.x - 14.25) - minimo) <= 1.0


def test_media_vuelta_hacia_el_costado_con_mas_lugar():
    c = conductor()
    mundo = Mundo(pared_x=20.0, izquierda=8.0, derecha=18.0)
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(1, Mover.Goal.IR_A_SALIDA, Mover.Goal.VUELTA, '')
    giros = []

    def anotar(c):
        if c.etapa == GIRANDO:
            giros.append(c._orden[1])
        return resultados(c)
    correr(c, mundo, segundos=60.0, hasta=anotar)
    assert [g for g in giros if g != 0][0] < 0   # arranco a la derecha (mas lugar)


# ===== Pedido nuevo mientras trabaja =====

def test_pedido_nuevo_cancela_el_anterior():
    c = conductor()
    mundo = Mundo(pared_x=30.0)
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(1, Mover.Goal.IR_A_SALIDA, Lugar.IZQUIERDA, '')
    c.paso(mundo.entrada())
    c.nuevo_pedido(2, Mover.Goal.IR_A_SALIDA, Lugar.DERECHA, '')
    assert (1, Mover.Result.CANCELADA) in resultados(c)
    correr(c, mundo, hasta=lambda c: (2, Mover.Result.TERMINADA) in resultados(c))
    assert abs(mundo.rumbo + G(90)) <= G(5)


def test_cancelar_frena():
    c = conductor()
    c.cambio_de_modo(auto=True, terminado=False)
    c.nuevo_pedido(3, Mover.Goal.IR_A_SALIDA, Lugar.IZQUIERDA, '')
    c.cancelar(3)
    assert (3, Mover.Result.CANCELADA) in resultados(c) and c.etapa == ESPERANDO


# ===== Sin IMU =====

def test_sin_imu_avisa_una_vez_cuando_ya_esta_andando():
    c = conductor()
    c.paso(Mundo(imu=False).entrada())
    assert not c.salidas                     # quieto: la IMU puede estar calibrandose
    c.cambio_de_modo(auto=True, terminado=False)
    c.paso(Mundo(imu=False).entrada())
    c.paso(Mundo(imu=False).entrada())
    assert sum(1 for t, d in c.salidas if t == AVISO and 'sin IMU' in d) == 1


# ===== El cubo =====

def test_acercarse_guarda_el_cardinal_y_la_vuelta_lo_usa():
    c = conductor()
    mundo = Mundo(rumbo=G(3))
    c.cambio_de_modo(auto=True, terminado=False)
    c.paso(mundo.entrada())
    c.nuevo_pedido(1, Mover.Goal.ACERCARSE, '', 'red')
    assert c.etapa == ACERCANDO and math.isclose(c.cardinal_guardado, 0.0)
    mundo.rumbo = G(50)           # siguiendo al cubo quedo mirando a 50 grados
    c.paso(mundo.entrada())
    c.nuevo_pedido(2, Mover.Goal.IR_A_SALIDA, Mover.Goal.VUELTA, '')
    assert c.etapa == RETIRANDOSE  # primero se aleja del cilindro
    correr(c, mundo, segundos=60.0,
           hasta=lambda c: (2, Mover.Result.TERMINADA) in resultados(c))
    # vuelve por donde vino: el guardado (0) + 180, no el mas cercano a 50 (90) + 180
    assert abs(abs(math.atan2(math.sin(mundo.rumbo), math.cos(mundo.rumbo))) - math.pi) <= G(5)
    assert c.cardinal_guardado is None
