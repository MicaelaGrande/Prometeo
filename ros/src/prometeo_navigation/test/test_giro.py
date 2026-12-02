# Pruebas del giro con la escalera de rescate (giro.py). Sin robot y sin simulador:
# un "robot de mentira" suma al angulo lo que se le manda girar.
# Correr con: source install/setup.bash && python3 -m pytest src/prometeo_navigation/test

import math

from prometeo_navigation.giro import (
    BLOQUEADO, DESPEGANDO, FUENTE_ENCODERS, FUENTE_IMU, FUENTE_TIEMPO, MIRANDO,
    NO_LLEGA, NO_SE_MUEVE, SACUDIENDO, SIN_TIEMPO, TERMINADO, Giro, ParametrosGiro,
    elegir_fuente, puede_ver_si_se_mueve)

G = math.radians
DT = 0.05   # 20 vueltas por segundo, como el nodo


def parametros(**cambios):
    valores = dict(
        tolerancia=G(5), tolerancia_aceptable=G(15), espera_quieto_s=0.3, max_correcciones=3, factor_suave=0.5,
        ganancia=2.0, giro_min=0.35, giro_max=0.9, margen_media_vuelta=G(20),
        sin_moverse=G(2), sin_moverse_s=0.5, despegue_cm=3.0, velocidad_despegue=0.05,
        tiempo_max_despegue_s=2.0, max_despegues=2, sacudida=G(12), max_sacudidas=2,
        tiempo_max_s=15.0)
    valores.update(cambios)
    return ParametrosGiro(**valores)


class RobotDeMentira:
    """Suma al angulo lo que se le manda (con un poco de inercia si se pide)."""

    def __init__(self, angulo=0.0, trabado_hasta_cm=None, inercia=0.0):
        self.angulo = angulo
        self.avanzado_cm = 0.0
        self.trabado_hasta_cm = trabado_hasta_cm   # gira recien al retroceder esto
        self.inercia = inercia                     # s: al frenar sigue girando velocidad * esto
        self.giro_anterior = 0.0
        self.etapas = []

    def trabado(self):
        return (self.trabado_hasta_cm is not None
                and -self.avanzado_cm < self.trabado_hasta_cm)

    def mover(self, avance, giro):
        self.avanzado_cm += avance * DT * 100
        if not self.trabado():
            self.angulo += giro * DT
            if giro == 0.0 and self.giro_anterior != 0.0:
                self.angulo += self.giro_anterior * self.inercia
        self.giro_anterior = giro


def correr(giro, robot, segundos=20.0):
    t = 0.0
    while not giro.termino() and t < segundos:
        robot.etapas.append(giro.etapa)
        robot.mover(*giro.paso(robot.angulo, robot.avanzado_cm, t))
        t += DT
    return t


# ===== De donde sale el angulo =====

def test_manda_la_imu():
    assert elegir_fuente(imu_lista=True, encoders_frescos=True) == FUENTE_IMU


def test_encoders_solo_sin_imu():
    assert elegir_fuente(imu_lista=False, encoders_frescos=True) == FUENTE_ENCODERS


def test_el_tiempo_es_la_ultima_opcion():
    assert elegir_fuente(imu_lista=False, encoders_frescos=False) == FUENTE_TIEMPO


def test_con_el_tiempo_no_se_puede_saber_si_se_mueve():
    assert puede_ver_si_se_mueve(FUENTE_IMU)
    assert not puede_ver_si_se_mueve(FUENTE_TIEMPO)


# ===== Giro normal =====

def test_gira_90_y_termina_dentro_de_la_tolerancia():
    robot = RobotDeMentira()
    giro = Giro(G(90), 0, parametros(), 0.0)
    correr(giro, robot)
    assert giro.etapa == TERMINADO
    assert abs(robot.angulo - G(90)) <= G(5)


def test_antes_de_terminar_mira_quieto():
    robot = RobotDeMentira()
    giro = Giro(G(90), 0, parametros(), 0.0)
    correr(giro, robot)
    assert MIRANDO in robot.etapas


def test_terminado_ya_no_manda_nada():
    robot = RobotDeMentira()
    giro = Giro(G(90), 0, parametros(), 0.0)
    correr(giro, robot)
    assert giro.paso(robot.angulo, 0.0, 30.0) == (0.0, 0.0)


def test_si_se_pasa_por_inercia_corrige_para_atras():
    robot = RobotDeMentira(inercia=0.5)
    giro = Giro(G(90), 0, parametros(ganancia=6.0, giro_min=0.15), 0.0)   # llega rapido: se pasa
    ordenes = []
    t = 0.0
    while not giro.termino() and t < 20.0:
        orden = giro.paso(robot.angulo, robot.avanzado_cm, t)
        ordenes.append(orden[1])
        robot.mover(*orden)
        t += DT
    assert min(ordenes) < 0     # en algun momento giro para la derecha (para atras)
    assert giro.etapa == TERMINADO and abs(robot.angulo - G(90)) <= G(5)


def test_aprende_la_inercia_y_frena_antes():
    robot = RobotDeMentira(inercia=0.5)    # al frenar sigue girando bastante
    giro = Giro(G(90), 0, parametros(ganancia=6.0, giro_min=0.15), 0.0)
    correr(giro, robot)
    assert giro.anticipo > 0
    assert giro.etapa == TERMINADO and abs(robot.angulo - G(90)) <= G(5)


def test_si_a_la_velocidad_minima_igual_se_pasa_lo_acepta_y_avisa():
    # A 0,35 rad/s sigue 10 grados al frenar: nunca puede quedar en +-5.
    # Queda cerca (menos de 15): lo acepta y avisa. Arreglo de verdad: bajar el
    # giro minimo del firmware.
    robot = RobotDeMentira(inercia=0.5)
    giro = Giro(G(90), 0, parametros(), 0.0)
    correr(giro, robot)
    assert giro.etapa == TERMINADO and 'impreciso' in giro.aviso
    assert abs(robot.angulo - G(90)) <= G(15)


def test_si_falta_menos_que_el_anticipo_da_un_solo_empujon():
    giro = Giro(G(90), 0, parametros(), 0.0)
    giro.anticipo = G(10)
    assert giro.paso(G(83), 0.0, 0.0)[1] > 0      # empujon
    assert giro.paso(G(84), 0.0, 0.05) == (0.0, 0.0)   # y frena: la inercia hace el resto


def test_a_la_derecha():
    robot = RobotDeMentira()
    giro = Giro(G(-90), 0, parametros(), 0.0)
    correr(giro, robot)
    assert giro.etapa == TERMINADO and abs(robot.angulo + G(90)) <= G(5)


# ===== Oscilar =====

def mirar(giro, angulo, t):
    """Lleva el giro a MIRANDO y deja que mire con este angulo."""
    giro.etapa, giro._desde = MIRANDO, t
    return giro.paso(angulo, 0.0, t + 1.0)


def test_si_oscila_pasa_a_modo_suave():
    giro = Giro(G(90), 0, parametros(), 0.0)
    mirar(giro, G(100), 0.0)    # se paso a la izquierda
    mirar(giro, G(82), 1.0)     # se paso a la derecha
    assert not giro.suave
    mirar(giro, G(97), 2.0)     # otra vez a la izquierda: oscila
    assert giro.suave


def test_en_modo_suave_gira_mas_despacio():
    normal = Giro(G(90), 0, parametros(), 0.0)
    suave = Giro(G(90), 0, parametros(), 0.0)
    suave.suave = True
    assert abs(suave.paso(0.0, 0.0, 0.0)[1]) < abs(normal.paso(0.0, 0.0, 0.0)[1])


def test_en_modo_suave_nunca_baja_del_minimo():
    giro = Giro(G(90), 0, parametros(), 0.0)
    giro.suave = True
    assert abs(giro.paso(G(80), 0.0, 0.0)[1]) >= 0.35


def test_sin_correcciones_pasa_a_suave_y_si_quedo_cerca_lo_acepta_y_avisa():
    giro = Giro(G(90), 0, parametros(), 0.0)
    for i in range(4):   # siempre le falta lo mismo (no oscila)
        mirar(giro, G(80), i)
    assert giro.suave and not giro.termino()
    for i in range(4):
        mirar(giro, G(80), 10 + i)
    assert giro.etapa == TERMINADO and 'impreciso' in giro.aviso


def test_si_quedo_lejos_bloquea():
    giro = Giro(G(90), 0, parametros(), 0.0)
    for i in range(8):
        mirar(giro, G(60), i)
    assert giro.etapa == BLOQUEADO and giro.motivo == NO_LLEGA and giro.aviso == ''


def test_giro_bien_hecho_no_avisa():
    robot = RobotDeMentira()
    giro = Giro(G(90), 0, parametros(), 0.0)
    correr(giro, robot)
    assert giro.etapa == TERMINADO and giro.aviso == ''


# ===== Trabado =====

def test_trabado_primero_se_despega_para_atras():
    robot = RobotDeMentira(trabado_hasta_cm=2.0)   # al retroceder 2 cm se suelta
    giro = Giro(G(90), 0, parametros(), 0.0)
    correr(giro, robot)
    assert DESPEGANDO in robot.etapas and SACUDIENDO not in robot.etapas
    assert robot.avanzado_cm < 0
    assert giro.etapa == TERMINADO


def test_si_despegarse_no_alcanza_se_sacude():
    robot = RobotDeMentira(trabado_hasta_cm=100.0)   # no se suelta nunca
    giro = Giro(G(90), 0, parametros(tiempo_max_s=60.0), 0.0)
    correr(giro, robot, segundos=60.0)
    assert giro.despegues == 2 and giro.sacudidas == 2
    assert giro.etapa == BLOQUEADO and giro.motivo == NO_SE_MUEVE


def test_trabado_nunca_manda_mas_fuerza():
    robot = RobotDeMentira(trabado_hasta_cm=100.0)
    giro = Giro(G(90), 0, parametros(tiempo_max_s=60.0), 0.0)
    ordenes = []
    t = 0.0
    while not giro.termino() and t < 60.0:
        orden = giro.paso(robot.angulo, robot.avanzado_cm, t)
        ordenes.append(abs(orden[1]))
        robot.mover(*orden)
        t += DT
    assert max(ordenes) <= 0.9


def test_sacudirse_es_para_el_lado_contrario():
    robot = RobotDeMentira(trabado_hasta_cm=100.0)
    giro = Giro(G(90), 0, parametros(max_despegues=0, tiempo_max_s=60.0), 0.0)
    t = 0.0
    while giro.etapa != SACUDIENDO and t < 10.0:
        robot.mover(*giro.paso(robot.angulo, robot.avanzado_cm, t))
        t += DT
    assert giro._sacudida_objetivo < robot.angulo   # queria ir a la izquierda: se sacude a la derecha


def test_con_el_tiempo_como_fuente_no_detecta_trabado():
    robot = RobotDeMentira(trabado_hasta_cm=100.0)
    giro = Giro(G(90), 0, parametros(), 0.0, ve_si_se_mueve=False)
    correr(giro, robot)
    assert DESPEGANDO not in robot.etapas


# ===== Presupuesto =====

def test_se_acaba_el_tiempo():
    robot = RobotDeMentira(trabado_hasta_cm=100.0)
    giro = Giro(G(90), 0, parametros(), 0.0, ve_si_se_mueve=False)
    correr(giro, robot, segundos=20.0)
    assert giro.etapa == BLOQUEADO and giro.motivo == SIN_TIEMPO


# ===== Media vuelta =====

def test_media_vuelta_respeta_el_sentido():
    robot = RobotDeMentira(angulo=G(0.1))   # el ruido diria "por la derecha"
    giro = Giro(math.pi, +1, parametros(), 0.0)
    orden = giro.paso(robot.angulo, 0.0, 0.0)
    assert orden[1] > 0                       # pero va por la izquierda, como se eligio
    correr(giro, robot)
    assert giro.etapa == TERMINADO
