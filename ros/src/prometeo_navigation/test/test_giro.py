# Pruebas del giro con la escalera de rescate (giro.py). Sin robot y sin simulador:
# un "robot de mentira" suma al angulo lo que se le manda girar.
# Correr con: source install/setup.bash && python3 -m pytest src/prometeo_navigation/test

import math

import pytest

from prometeo_navigation.giro import (
    BLOQUEADO, DESPEGANDO, FUENTE_ENCODERS, FUENTE_IMU, FUENTE_TIEMPO, MIRANDO,
    NO_LLEGA, NO_SE_MUEVE, SACUDIENDO, SIN_TIEMPO, TERMINADO, Giro, ParametrosGiro,
    VigiaImu, elegir_fuente, puede_ver_si_se_mueve)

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
    assert giro.paso(G(83), 0.0, 0.05)[1] > 0     # todavia no se movio: sigue empujando
    assert giro.paso(G(85.5), 0.0, 0.1) == (0.0, 0.0)   # se movio 2 grados: frena


# ===== El robot real (03/12): tarda en arrancar y sigue de largo =====

class RobotReal:
    """Como el robot del 03/12: con la orden de girar tarda 'arranque' s en moverse
    (rampa del firmware + wifi) y al frenar sigue girando 'sigue' s a la misma velocidad."""

    def __init__(self, angulo=0.0, arranque=0.7, sigue=0.3, factor=1.5, rampa=0.0):
        self.angulo = angulo
        self.avanzado_cm = 0.0
        self.arranque, self.sigue, self.factor = arranque, sigue, factor
        self.rampa = rampa              # s para llegar a toda velocidad (0 = de golpe)
        self._mandando_desde = 0.0      # s seguidos con orden de girar
        self._w = 0.0                   # rad/s de verdad
        self._sigue_t = 0.0
        self.etapas = []

    def mover(self, avance, giro):
        self.avanzado_cm += avance * DT * 100
        if giro != 0.0:
            self._mandando_desde += DT
            if self._mandando_desde >= self.arranque:
                tope = giro * self.factor
                if self.rampa > 0:      # acelera de a poco, como la rampa del firmware
                    paso = abs(tope) * DT / self.rampa
                    self._w = math.copysign(min(abs(self._w) + paso, abs(tope)), tope)
                else:
                    self._w = tope
            self._sigue_t = self.sigue
        else:
            self._mandando_desde = 0.0
            if self._sigue_t > 0:
                self._sigue_t -= DT
            else:
                self._w = 0.0
        self.angulo += self._w * DT


def parametros_reales(**cambios):
    valores = dict(giro_min=0.85, giro_max=1.1, sin_moverse_s=1.5, tolerancia_aceptable=G(15))
    valores.update(cambios)
    return parametros(**valores)


def test_robot_real_un_empujon_de_50_ms_no_lo_mueve_pero_el_nuevo_si():
    robot = RobotReal()
    giro = Giro(G(20), 0, parametros_reales(), 0.0, anticipo=G(35))
    correr(giro, robot, segundos=3.0)
    assert abs(robot.angulo) > G(2)          # el empujon lo movio
    assert giro.giro_por_empujon > G(2)      # y aprendio cuanto gira


def test_robot_real_dobla_90_sin_bloquearse_ni_oscilar():
    # 03/12 16:58: se pasaba 40 grados de un lado y del otro hasta BLOQUEADA
    robot = RobotReal(angulo=G(98))
    giro = Giro(0.0, 0, parametros_reales(), 0.0)
    correr(giro, robot, segundos=30.0)
    assert giro.etapa == TERMINADO
    assert abs(robot.angulo) <= G(15)
    assert giro.correcciones <= 3


def test_si_corregir_lo_pasaria_mas_lo_acepta():
    giro = Giro(G(90), 0, parametros(), 0.0, giro_por_empujon=G(25))
    mirar(giro, G(80), 0.0)                  # faltan 10: un empujon de 25 lo pasaria a -15
    assert giro.etapa == TERMINADO and 'corregir lo pasaria mas' in giro.aviso


def test_si_falta_mucho_corrige_aunque_el_empujon_sea_grande():
    giro = Giro(G(90), 0, parametros(), 0.0, giro_por_empujon=G(25))
    mirar(giro, G(70), 0.0)                  # faltan 20: mas que lo aceptable
    assert not giro.termino()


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


class RobotConFirmware:
    """Como el robot real del 03/12 con el firmware de hoy (TURN_MIN_DUTY 70%): gire lo
    que se le pida, gira a 'w_real' (~200 grados/s). Tarda 'arranque' s en moverse,
    acelera en 'rampa' s y al frenar desacelera en 'frena' s (sigue ~25 grados)."""

    def __init__(self, angulo=0.0, w_real=G(200), arranque=0.6, rampa=0.5, frena=0.25):
        self.angulo, self.avanzado_cm = angulo, 0.0
        self.w_real, self.arranque, self.rampa, self.frena = w_real, arranque, rampa, frena
        self._mandando = 0.0
        self._w = 0.0
        self.etapas = []

    def mover(self, avance, giro):
        self.avanzado_cm += avance * DT * 100
        if giro != 0.0:
            if self._w != 0.0 and math.copysign(1, giro) != math.copysign(1, self._w):
                self._mandando = 0.0          # cambio de sentido: arranca de nuevo
            self._mandando += DT
            if self._mandando >= self.arranque:
                tope = math.copysign(self.w_real, giro)
                paso = self.w_real * DT / self.rampa
                self._w = math.copysign(min(abs(self._w) + paso, self.w_real), tope)
        else:
            self._mandando = 0.0
            paso = self.w_real * DT / self.frena
            self._w = math.copysign(max(abs(self._w) - paso, 0.0), self._w)
        self.angulo += self._w * DT


def girar_varias_veces(robot, objetivos):
    """Gira a cada objetivo pasando lo aprendido. Devuelve [(pasada, giro), ...]."""
    anticipo, empujon = 0.0, 0.0
    resultado = []
    for objetivo in objetivos:
        giro = Giro(objetivo, 0, parametros_reales(), 0.0, anticipo=anticipo,
                    giro_por_empujon=empujon)
        sentido = math.copysign(1, math.remainder(objetivo - robot.angulo, 2 * math.pi))
        pasada, t = 0.0, 0.0
        while not giro.termino() and t < 30.0:
            robot.mover(*giro.paso(robot.angulo, robot.avanzado_cm, t))
            falta = math.remainder(objetivo - robot.angulo, 2 * math.pi) * sentido
            pasada = max(pasada, -falta)          # cuanto se paso del objetivo
            t += DT
        anticipo, empujon = giro.anticipo, giro.giro_por_empujon
        resultado.append((pasada, giro))
    return resultado


def test_robot_real_aprende_el_anticipo_de_la_frenada_rapida_no_del_empujon():
    # 03/12: aprendia del ultimo empujon (sigue poco) y en el giro siguiente frenaba
    # tarde y se pasaba ~30 grados (medido: 17-37 en cada giro)
    robot = RobotConFirmware()
    giros = girar_varias_veces(robot, (G(90), G(180), G(-90), G(0), G(90)))
    for pasada, giro in giros:
        assert giro.etapa == TERMINADO
    assert all(giro.anticipo > G(15) for _, giro in giros)   # el de la frenada rapida
    assert max(pasada for pasada, _ in giros[1:]) < G(15)    # ya aprendido: no se pasa


# ===== IMU congelada (VigiaImu, 08/12) =====

def test_vigia_imu_viva_girando_no_es_congelada():
    # llega un valor nuevo cada 0.1 s mientras gira
    v = VigiaImu(0.3, 0.05, 21.0)
    for i in range(20):
        assert not v.paso(-90.0 - i * 3, (0.2, -0.2), 0.05, i * 0.05)


def test_vigia_ruedas_girando_y_la_imu_sin_valores_nuevos_es_congelada():
    # 14:59: el ultimo angulo llego y las ruedas siguieron girando fuerte
    v = VigiaImu(0.3, 0.05, 21.0)
    v.paso(-115.7, (0.2, -0.1), 0.05, 0.0)
    t = 0.0
    while t < 0.25:
        t += 0.05
        assert not v.paso(-115.7, (0.3, -0.2), 0.05, t)      # valor viejo repetido
    assert v.paso(None, (0.36, -0.34), 0.05, 0.35)            # ya ni llega (viejo)


def test_vigia_quieto_sin_valores_nuevos_no_es_congelada():
    # quieto la IMU puede tardar en mandar: sin ruedas girando no dice nada
    v = VigiaImu(0.3, 0.05, 21.0)
    v.paso(10.0, (0.0, 0.0), 0.05, 0.0)
    for i in range(1, 40):
        assert not v.paso(10.0, (0.01, -0.01), 0.05, i * 0.05)


def test_vigia_vuelve_a_confiar_con_un_valor_nuevo():
    v = VigiaImu(0.3, 0.05, 21.0)
    v.paso(0.0, (0.2, -0.2), 0.05, 0.0)
    for i in range(1, 10):
        v.paso(0.0, (0.2, -0.2), 0.05, i * 0.05)
    assert v.congelada
    assert not v.paso(-40.0, (0.0, 0.0), 0.05, 0.6)


def test_vigia_estima_con_lo_que_giraron_las_ruedas():
    # derecha hacia atras e izquierda adelante = gira a la derecha (negativo)
    v = VigiaImu(0.3, 0.05, 20.0)
    v.paso(-90.0, (0.0, 0.0), 0.05, 0.0)
    for i in range(1, 11):                     # 0.5 s a 0.1 m/s por lado: 5 cm cada uno
        v.paso(None, (0.1, -0.1), 0.05, i * 0.05)
    # (-5 - 5) / 20 = -0.5 rad = -28.6 grados
    assert math.degrees(v.angulo_estimado()) == pytest.approx(-90 - 28.65, abs=0.1)


def test_vigia_apagada_nunca_avisa():
    v = VigiaImu(0.0, 0.05, 21.0)
    v.paso(0.0, (0.3, -0.3), 0.05, 0.0)
    for i in range(1, 40):
        assert not v.paso(0.0, (0.3, -0.3), 0.05, i * 0.05)
