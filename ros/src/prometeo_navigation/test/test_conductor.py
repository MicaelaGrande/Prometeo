# Pruebas del conductor del mover (conductor.py). Sin robot y sin simulador.
# Correr con: source install/setup.bash && python3 -m pytest src/prometeo_navigation/test

import math
from dataclasses import replace

from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar

from prometeo_navigation.acercar import Garra, ParametrosAcercar
from prometeo_navigation.acomodar import ParametrosAcomodo
from prometeo_navigation.avanzar import ParametrosAvance
from prometeo_navigation.conductor import (
    PEDIR_MIRAR,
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


def primer_giro_de_media_vuelta(izquierda, derecha):
    c = conductor()
    mundo = Mundo(pared_x=20.0, izquierda=izquierda, derecha=derecha)
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(1, Mover.Goal.IR_A_SALIDA, Mover.Goal.VUELTA, '')
    giros = []

    def anotar(c):
        if c.etapa == GIRANDO and c._orden[1] != 0:
            giros.append(c._orden[1])
        return giros
    correr(c, mundo, segundos=60.0, hasta=anotar)
    return giros[0]


def test_media_vuelta_prefiere_la_izquierda_si_la_derecha_no_tiene_mucho_mas_lugar():
    # Al robot real le cuesta mas girar a la derecha (03/12)
    assert primer_giro_de_media_vuelta(izquierda=12.0, derecha=15.0) > 0
    assert primer_giro_de_media_vuelta(izquierda=13.0, derecha=13.0) > 0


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


# ===== Pausa por desconexion (robot real 03/12: wifi cortado 20 s) =====

def sin_conexion(mundo):
    return replace(mundo.entrada(), desconectada=True)


def avisos(c, texto):
    return [d for t, d in c.salidas if t == AVISO and texto in d]


def test_sin_conexion_frena_y_al_volver_sigue_avanzando():
    c = conductor()
    mundo = Mundo()
    c.cambio_de_modo(auto=True, terminado=False)
    correr(c, mundo, segundos=1.0)
    for _ in range(100):                     # 5 s sin conexion
        orden = c.paso(sin_conexion(mundo))
        assert orden == (0.0, 0.0)
        mundo.mover(*orden)
    assert c.etapa == AVANZANDO and avisos(c, 'sin conexion')
    assert c.paso(mundo.entrada())[0] > 0    # volvio: sigue solo
    assert avisos(c, 'volvio la conexion')


def test_un_giro_con_20_s_sin_conexion_no_se_vence_y_termina():
    # Sin la pausa, el giro (15 s como maximo) se vencia y contestaba "no pude girar"
    c = conductor()
    mundo = Mundo(pared_x=30.0)
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(7, Mover.Goal.IR_A_SALIDA, Lugar.IZQUIERDA, '')
    correr(c, mundo, hasta=lambda c: c.etapa == GIRANDO and mundo.rumbo > G(30))
    rumbo = mundo.rumbo
    for _ in range(400):                     # 20 s sin conexion, a mitad del giro
        mundo.mover(*c.paso(sin_conexion(mundo)))
    assert mundo.rumbo == rumbo and c.etapa == GIRANDO    # quieto y congelado
    correr(c, mundo, segundos=mundo.t + 30.0, hasta=lambda c: resultados(c))
    assert (7, Mover.Result.TERMINADA) in resultados(c)
    assert abs(mundo.rumbo - G(90)) <= G(5)


def test_sin_imu_pero_con_conexion_no_pausa():
    c = conductor()
    c.cambio_de_modo(auto=True, terminado=False)
    assert c.paso(Mundo(imu=False).entrada())[0] > 0
    assert not avisos(c, 'sin conexion')


def test_en_manual_la_desconexion_no_avisa():
    c = conductor()
    c.paso(sin_conexion(Mundo()))
    c.paso(Mundo().entrada())
    assert not c.salidas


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


# ===== Red de seguridad: un error del codigo no lo deja muerto =====

def correr_seguro(c, mundo, segundos=30.0, hasta=None):
    while mundo.t < segundos:
        avance, giro, _ = c.paso_seguro(mundo.entrada())
        mundo.mover(avance, giro)
        if hasta and hasta(c):
            return


class PiezaQueFalla:
    """Envuelve la pieza actual y tira un error las primeras 'veces' vueltas."""

    def __init__(self, pieza, veces):
        self.pieza, self.veces = pieza, veces

    def __getattr__(self, nombre):
        return getattr(self.pieza, nombre)

    def paso(self, *a, **k):
        if self.veces > 0:
            self.veces -= 1
            raise AttributeError('un error de prueba')
        return self.pieza.paso(*a, **k)


def girando_a_medias(rumbo=G(30)):
    c = conductor()
    mundo = Mundo(pared_x=30.0)
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(7, Mover.Goal.IR_A_SALIDA, Lugar.IZQUIERDA, '')
    correr(c, mundo, hasta=lambda c: c.etapa == GIRANDO and mundo.rumbo > rumbo)
    return c, mundo


def test_un_error_a_mitad_del_giro_rehace_el_giro_y_termina():
    c, mundo = girando_a_medias()
    c._pieza = PiezaQueFalla(c._pieza, 1)
    avance, giro, error = c.paso_seguro(mundo.entrada())
    assert (avance, giro) == (0.0, 0.0) and 'un error de prueba' in error
    assert avisos(c, 'rehago la maniobra')
    correr_seguro(c, mundo, segundos=mundo.t + 30.0, hasta=lambda c: resultados(c))
    assert (7, Mover.Result.TERMINADA) in resultados(c)
    assert abs(mundo.rumbo - G(90)) <= G(5)     # al mismo objetivo, no a uno nuevo


def test_dos_errores_seguidos_contesta_bloqueada_y_pide_mirar():
    c, mundo = girando_a_medias()
    c._pieza = PiezaQueFalla(c._pieza, 1)
    c.paso_seguro(mundo.entrada())
    c._pieza = PiezaQueFalla(c._pieza, 1)
    c.paso_seguro(mundo.entrada())
    assert (7, Mover.Result.BLOQUEADA) in resultados(c)
    assert PEDIR_MIRAR in [t for t, _ in c.salidas] and c.etapa == ESPERANDO


def test_errores_que_no_paran_frena_y_no_se_cae():
    c = conductor()
    mundo = Mundo()
    c.cambio_de_modo(auto=True, terminado=False)
    c.paso = lambda e: 1 / 0                    # todo falla
    for _ in range(50):
        assert c.paso_seguro(mundo.entrada())[:2] == (0.0, 0.0)
    assert avisos(c, 'freno y espero')


def test_despues_de_un_rato_sin_errores_la_escalera_empieza_de_nuevo():
    c, mundo = girando_a_medias()
    c._pieza = PiezaQueFalla(c._pieza, 1)
    c.paso_seguro(mundo.entrada())
    correr_seguro(c, mundo, segundos=mundo.t + 3.0)     # 3 s sin errores
    assert c._errores == 0


# ===== Giro que no sale: no se rinde enseguida =====

def test_giro_bloqueado_se_reintenta_desde_donde_quedo():
    c, mundo = girando_a_medias()
    objetivo = c._pieza.objetivo
    c._pieza.etapa, c._pieza.motivo = 'bloqueado', 'prueba'
    c._girado()
    assert c.etapa == GIRANDO and c._pieza.objetivo == objetivo
    assert avisos(c, 'reintento 1 de 2') and not resultados(c)


def test_giro_bloqueado_muchas_veces_contesta_bloqueada_y_pide_mirar():
    c, mundo = girando_a_medias()
    for _ in range(3):
        c._pieza.etapa, c._pieza.motivo = 'bloqueado', 'prueba'
        c._girado()
    assert (7, Mover.Result.BLOQUEADA) in resultados(c)
    assert PEDIR_MIRAR in [t for t, _ in c.salidas]


def test_la_base_del_pedido_no_cambia_a_mitad_del_giro():
    # A 50 grados el cardinal mas cercano ya es 90: si se recalculara, giraria de mas
    c, mundo = girando_a_medias(rumbo=G(50))
    c.angulo = G(50)
    assert c._base() == 0.0


# ===== Esperar a la IMU despues de un reinicio de la ESP32 =====

def conductor_con_espera_imu():
    return Conductor(GEO, PG, PA, PV, PC, GARRA, separacion_efectiva_cm=21.0,
                     desvio_max_cardinal=G(20), espera_imu_s=8.0)


def imu_calibrando(mundo):
    return replace(mundo.entrada(), imu_grados=None, imu_lista=False)


def test_imu_calibrando_despues_de_estar_lista_espera_quieto_y_sigue():
    # Robot real 03/12 18:33: sin esperar, la IMU nunca terminaba de calibrar
    c = conductor_con_espera_imu()
    mundo = Mundo()
    c.cambio_de_modo(auto=True, terminado=False)
    correr(c, mundo, segundos=1.0)
    for _ in range(60):                       # 3 s calibrando
        orden = c.paso(imu_calibrando(mundo))
        assert orden == (0.0, 0.0)
        mundo.mover(*orden)
    assert avisos(c, 'la IMU se esta calibrando')
    assert c.paso(mundo.entrada())[0] > 0     # quedo LISTA: sigue solo
    assert avisos(c, 'la IMU quedo lista')


def test_si_la_imu_no_vuelve_sigue_sin_imu():
    c = conductor_con_espera_imu()
    mundo = Mundo()
    c.cambio_de_modo(auto=True, terminado=False)
    correr(c, mundo, segundos=1.0)
    ordenes = []
    for _ in range(200):                      # 10 s sin IMU
        orden = c.paso(imu_calibrando(mundo))
        ordenes.append(orden)
        mundo.mover(*orden)
    assert all(o == (0.0, 0.0) for o in ordenes[:150])   # 7.5 s quieto
    assert ordenes[-1][0] > 0                              # despues de 8 s sigue
    assert avisos(c, 'sigo sin IMU')


def test_si_la_imu_nunca_estuvo_lista_no_espera():
    c = conductor_con_espera_imu()
    mundo = Mundo(imu=False)
    c.cambio_de_modo(auto=True, terminado=False)
    assert c.paso(mundo.entrada())[0] > 0


def test_un_giro_con_la_imu_calibrando_a_mitad_termina_bien():
    c = Conductor(GEO, PG, PA, PV, PC, GARRA, separacion_efectiva_cm=21.0,
                  desvio_max_cardinal=G(20), espera_imu_s=8.0)
    mundo = Mundo(pared_x=30.0)
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(7, Mover.Goal.IR_A_SALIDA, Lugar.IZQUIERDA, '')
    correr(c, mundo, hasta=lambda c: c.etapa == GIRANDO and mundo.rumbo > G(30))
    for _ in range(60):
        mundo.mover(*c.paso(imu_calibrando(mundo)))
    correr(c, mundo, segundos=mundo.t + 30.0, hasta=lambda c: resultados(c))
    assert (7, Mover.Result.TERMINADA) in resultados(c)
    assert abs(mundo.rumbo - G(90)) <= G(5)


def test_el_primer_giro_arranca_con_el_anticipo_de_partida():
    # 04/12: el primer giro de cada largada se pasaba ~25 grados porque el anticipo
    # arrancaba en 0 y recien se aprendia despues de pasarse
    c = Conductor(GEO, PG, PA, PV, PC, GARRA, separacion_efectiva_cm=21.0,
                  desvio_max_cardinal=G(20), anticipo_inicial=G(25))
    mundo = Mundo(pared_x=30.0)
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(7, Mover.Goal.IR_A_SALIDA, Lugar.IZQUIERDA, '')
    correr(c, mundo, hasta=lambda c: c.etapa == GIRANDO)
    assert abs(c._pieza.anticipo - G(25)) < 1e-9


# ===== IMU congelada a mitad del giro (08/12) =====

def test_imu_congelada_a_mitad_del_giro_frena_enseguida_y_al_volver_termina():
    # 14:59 en el 7: dejo de llegar el angulo y el robot siguio girando hasta chocar
    c = Conductor(GEO, PG, PA, PV, PC, GARRA, separacion_efectiva_cm=21.0,
                  desvio_max_cardinal=G(20), espera_imu_s=8.0, imu_congelada_s=0.3,
                  imu_congelada_ruedas=0.05)
    mundo = Mundo(pared_x=30.0)
    c.cambio_de_modo(auto=True, terminado=False)
    c.llego_un_lugar(esquina())
    c.paso(mundo.entrada())
    c.nuevo_pedido(7, Mover.Goal.IR_A_SALIDA, Lugar.IZQUIERDA, '')
    correr(c, mundo, hasta=lambda c: mundo.rumbo > G(30))
    congelado = math.degrees(mundo.rumbo)
    orden = c._orden
    frenado_en = None
    for i in range(20):                       # 1 s: la IMU repite el ultimo valor
        lado = orden[1] * 0.21 / 2            # m/s de cada rueda segun el giro mandado
        e = replace(mundo.entrada(), imu_grados=congelado, ruedas=(-lado, lado))
        orden = c.paso(e)
        mundo.mover(*orden)
        if orden == (0.0, 0.0) and frenado_en is None:
            frenado_en = i * DT
    assert frenado_en is not None and frenado_en <= 0.4
    assert avisos(c, 'IMU congelada')
    correr(c, mundo, hasta=lambda c: resultados(c))   # vuelve la IMU: termina el giro
    assert avisos(c, 'la IMU volvio a mandar angulo')
    assert (7, Mover.Result.TERMINADA) in resultados(c)
    assert abs(mundo.rumbo - G(90)) <= G(5)


# ===== Freno por pared cerca y nadie avisa (08/12) =====

def conductor_con_freno_cerca(espera_mirar_s=2.0):
    pv = replace(PV, parar_avance_cm=20.0, lecturas_parar=3, parar_venia_cm=45.0,
                 parar_venia_s=0.5)
    return Conductor(GEO, PG, PA, pv, PC, GARRA, separacion_efectiva_cm=21.0,
                     desvio_max_cardinal=G(20), espera_mirar_s=espera_mirar_s)


def test_freno_por_cerca_y_nadie_avisa_sigue_avanzando():
    # 16:35: el detector vio un pasillo y no aviso nada; el mover espero 34 s
    c = conductor_con_freno_cerca()
    mundo = Mundo(pared_x=80.0)
    c.cambio_de_modo(auto=True, terminado=False)
    correr(c, mundo, segundos=15.0, hasta=lambda c: c.etapa == ESPERANDO)
    assert c.etapa == ESPERANDO
    assert any(tipo == PEDIR_MIRAR for tipo, _ in c.salidas)
    frenado_en = mundo.x
    correr(c, mundo, segundos=mundo.t + 1.5)
    assert c.etapa == ESPERANDO and mundo.x == frenado_en     # espera
    correr(c, mundo, segundos=mundo.t + 1.0)
    assert avisos(c, 'nadie aviso un lugar')
    assert mundo.x > frenado_en                               # siguio, sin el freno de 20


def test_freno_por_cerca_y_llega_un_lugar_no_sigue_solo():
    c = conductor_con_freno_cerca()
    mundo = Mundo(pared_x=80.0)
    c.cambio_de_modo(auto=True, terminado=False)
    correr(c, mundo, segundos=15.0, hasta=lambda c: c.etapa == ESPERANDO)
    c.llego_un_lugar(esquina())
    frenado_en = mundo.x
    correr(c, mundo, segundos=mundo.t + 4.0)
    assert c.etapa == ESPERANDO and mundo.x == frenado_en
    assert not avisos(c, 'nadie aviso un lugar')


def test_el_servo_de_la_camara_vuelve_derecho_con_el_pedido_siguiente():
    from prometeo_navigation.conductor import SERVO_CAMARA
    c = conductor()
    c.servo_camara = 97.0
    c._mandar_servo(90.0)
    assert (SERVO_CAMARA, 90) in c.salidas and c.servo_camara == 90.0
    c.salidas.clear()
    c._mandar_servo(90.4)                   # menos de un grado: no lo manda
    assert c.salidas == []


def test_frente_que_no_coincide_con_las_ruedas_no_se_usa():
    # 11/12, el 9: F0 89, F1 63 (26 cm) pero las ruedas midieron una puerta de 57
    from prometeo_navigation.conductor import frente_no_coincide
    lugar = Lugar()
    lugar.tipo, lugar.frente_inicial, lugar.frente_final = Lugar.BIFURCACION, 89.6, 63.7
    lugar.ancho_puerta = 57.0
    assert frente_no_coincide(lugar)
    lugar.ancho_puerta = 30.0               # coinciden (26 contra 30): usa el frente
    assert not frente_no_coincide(lugar)
    lugar.ancho_puerta = -1.0               # sin dato de las ruedas: como antes
    assert not frente_no_coincide(lugar)
    lugar.ancho_puerta, lugar.frente_final = 57.0, -1.0   # sin F1: como antes
    assert not frente_no_coincide(lugar)


def test_volviendo_va_rapido_solo_hasta_cerca_del_lugar_siguiente():
    c = conductor()
    c.velocidad_vuelta = c.pv.velocidad + 0.03
    c.cambio_de_modo(auto=True, terminado=False)
    c.paso(Mundo().entrada())
    assert c._pieza.p.velocidad == c.pv.velocidad          # explorando: la normal
    c.rapido_cm = 30.0                                      # mapeo: 30 cm rapido
    c._empezar_a_avanzar()
    assert c._pieza.p.velocidad == c.velocidad_vuelta
    mundo = Mundo()
    correr(c, mundo, segundos=mundo.t + 6.0)
    assert c._pieza.p.velocidad == c.pv.velocidad          # despues de 30 cm, la normal
    c._empezar_a_avanzar()                                  # el mismo tramo otra vez: normal
    assert c._pieza.p.velocidad == c.pv.velocidad


def test_el_acomodo_descuenta_lo_que_se_corre_al_girar():
    # 11/12: girando a la izquierda se corre ~5,5 cm atras: el acomodo para 5,5 cm antes
    from dataclasses import replace
    c = conductor()
    c.pa = replace(c.pa, corre_giro_izq_cm=-5.5, corre_giro_der_cm=6.5)
    capturado = {}
    c._acomodar = lambda salida, **kw: capturado.update(kw)
    lugar = Lugar()
    lugar.tipo, lugar.frente_inicial, lugar.frente_final = Lugar.BIFURCACION, 120.0, 60.0
    c.lugar = lugar
    c._lecturas = (50.0, 30.0, 30.0)
    c._empezar_acomodo(Lugar.IZQUIERDA)
    sin = (120.0 + 60.0) / 2 - c.geo.costado_adelante
    assert abs(capturado['objetivo_frente'] - (sin - 5.5)) < 0.01
    capturado.clear()
    c._empezar_acomodo(Lugar.DERECHA)
    assert abs(capturado['objetivo_frente'] - (sin + 6.5)) < 0.01
    capturado.clear()
    lugar.ancho_puerta = 20.0          # el frente no coincide con las ruedas: el costado
    c._empezar_acomodo(Lugar.IZQUIERDA)
    assert capturado['adelanto_cm'] == 5.5
