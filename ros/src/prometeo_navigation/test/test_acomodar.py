# Pruebas de acomodarse en el punto de giro (acomodar.py). Sin robot y sin simulador:
# un "pasillo de mentira" calcula lo que medirian los ultrasonidos.
# Correr con: source install/setup.bash && python3 -m pytest src/prometeo_navigation/test

import math

from prometeo_navigation.acomodar import (
    BUSCANDO_BORDE, IZQUIERDA, RECENTRANDO, TERMINADO, Acomodar, ParametrosAcomodo,
    avance_desde_el_otro_borde, corrimiento_necesario, costado_necesario,
    retroceso_antes_de_recentrar,
    frente_minimo_para_girar, maniobra_para_correrse, objetivo_esquina, objetivo_puerta,
    tramo_desde_el_borde)
from prometeo_navigation.giro import ParametrosGiro
from prometeo_navigation.maniobras import Geometria

G = math.radians
DT = 0.05
GEO = Geometria(frente_adelante=14.25, costado_al_costado=7.0, costado_adelante=10.25)
RADIO = math.hypot(27.0 / 2, 16.0 / 2)    # robot.yaml: 27 x 16 -> ~15,7


def parametros(**cambios):
    valores = dict(
        tolerancia_cm=1.0, velocidad_max=0.04, velocidad_min_inicial=0.02,
        paso_velocidad=0.005, ganancia=0.01, lecturas_mediana=5, espera_quieto_s=0.3,
        sin_moverse_s=0.5, tiempo_max_s=30.0, distancia_parar_cm=3.0, costado_minimo_cm=4.0,
        radio_giro_cm=RADIO, margen_giro_cm=2.0, angulo_recentrar=G(30), max_recentrados=2,
        umbral_abierto_sin_ancho_cm=40.0)
    valores.update(cambios)
    return ParametrosAcomodo(**valores)


PG = ParametrosGiro(
    tolerancia=G(5), tolerancia_aceptable=G(15), espera_quieto_s=0.3, max_correcciones=3,
    factor_suave=0.5, ganancia=2.0, giro_min=0.35, giro_max=0.9, margen_media_vuelta=G(20),
    sin_moverse=G(2), sin_moverse_s=0.5, despegue_cm=3.0, velocidad_despegue=0.05,
    tiempo_max_despegue_s=2.0, max_despegues=2, sacudida=G(12), max_sacudidas=2,
    tiempo_max_s=15.0)


class Pasillo:
    """Pasillo de 40 a lo largo de x (paredes en y = +-20), pared adelante en
    pared_x (None = sin pared, sin eco) y una puerta a la izquierda entre puerta_x."""

    def __init__(self, x=0.0, y=0.0, rumbo=0.0, pared_x=None, puerta_x=None,
                 velocidad_minima=0.0):
        self.x, self.y, self.rumbo = x, y, rumbo
        self.pared_x = pared_x
        self.puerta_x = puerta_x
        self.velocidad_minima = velocidad_minima   # debajo de esto las ruedas no lo mueven
        self.avanzado_cm = 0.0

    def frente(self):
        if self.pared_x is None:
            return math.inf
        return self.pared_x - self.x - GEO.frente_adelante

    def izquierda(self):
        sensor_x = self.x + GEO.costado_adelante
        if self.puerta_x and self.puerta_x[0] <= sensor_x <= self.puerta_x[1]:
            return math.inf
        return 20.0 - self.y - GEO.costado_al_costado

    def derecha(self):
        return 20.0 + self.y - GEO.costado_al_costado

    def mover(self, avance, giro):
        if abs(avance) < self.velocidad_minima:
            avance = 0.0
        cm = avance * DT * 100
        self.avanzado_cm += cm
        self.x += cm * math.cos(self.rumbo)
        self.y += cm * math.sin(self.rumbo)
        self.rumbo += giro * DT


def correr(acomodo, pasillo, segundos=60.0):
    t = 0.0
    etapas = []
    while not acomodo.termino() and t < segundos:
        etapas.append(acomodo.etapa)
        orden = acomodo.paso(pasillo.rumbo, pasillo.frente(), pasillo.izquierda(),
                             pasillo.derecha(), pasillo.avanzado_cm, t)
        pasillo.mover(*orden)
        t += DT
    return etapas


def acomodo(**kw):
    return Acomodar(parametros(**kw.pop('p', {})), GEO, PG, 0.0, 0.0, **kw)


# ===== Cuentas =====

def test_esquina_con_ancho_al_medio_del_pasillo_nuevo():
    assert math.isclose(objetivo_esquina(40, parametros(), GEO), 5.75)


def test_esquina_nunca_mas_cerca_de_lo_que_deja_girar():
    minimo = frente_minimo_para_girar(parametros(), GEO)    # ~3,4
    assert math.isclose(objetivo_esquina(30, parametros(), GEO), minimo)
    assert math.isclose(objetivo_esquina(None, parametros(), GEO), minimo)


def test_puerta_con_eco():
    assert math.isclose(objetivo_puerta(80, 40, GEO), 49.75)
    assert objetivo_puerta(-1, 40, GEO) is None


def test_tramos_de_la_puerta_sin_eco():
    assert math.isclose(tramo_desde_el_borde(40, GEO), 9.75)
    assert math.isclose(avance_desde_el_otro_borde(30, GEO), 25.25)


def test_costado_necesario_para_girar():
    assert math.isclose(costado_necesario(parametros(), GEO), RADIO + 2 - 7)   # ~10,7


def test_centrado_no_hace_falta_correrse():
    assert corrimiento_necesario(13, 13, parametros(), GEO) == 0.0


def test_pegado_a_la_izquierda_se_corre_al_medio():
    assert math.isclose(corrimiento_necesario(6, 20, parametros(), GEO), -7)


def test_una_sola_pared_se_aleja_lo_justo():
    falta = costado_necesario(parametros(), GEO) - 6
    assert math.isclose(corrimiento_necesario(6, math.inf, parametros(), GEO), -falta)


def test_costado_abierto_no_cuenta_como_pared():
    # 08/12 16:39, curva 9: izquierda 79 (la salida), derecha 7. Antes "al medio" daba
    # 36 cm y retrocedio 72; ahora se aleja de la derecha lo justo (~4 cm, retrocede ~7)
    falta = costado_necesario(parametros(), GEO) - 7
    corr = corrimiento_necesario(79, 7, parametros(), GEO, abierto_cm=40)
    assert math.isclose(corr, falta) and corr < 5
    assert maniobra_para_correrse(corr, G(30))[1] < 10


def test_maniobra_para_correrse_a_la_izquierda():
    # 08/12: gira hacia el lado libre (izquierda) y avanza, no hacia la pared
    giro, avance = maniobra_para_correrse(4, G(30))
    assert giro > 0 and math.isclose(avance, 8)      # gira a la izquierda y avanza 8


def test_retrocede_antes_si_adelante_no_hay_lugar():
    # avanzar 8 a 30 grados son ~6,9 hacia adelante; + parar 3 + margen 3 = 12,9
    assert math.isclose(retroceso_antes_de_recentrar(6.0, 8.0, G(30), 3.0),
                        8 * math.cos(G(30)) + 3 + 3 - 6)
    assert retroceso_antes_de_recentrar(40.0, 8.0, G(30), 3.0) == 0.0
    assert retroceso_antes_de_recentrar(1.0, 8.0, G(30), 3.0) == 8.0      # como mucho avance


def test_pegado_a_la_izquierda_en_una_esquina_nunca_apunta_a_la_pared_roja():
    # izquierda a 3 cm (roja), pared adelante cerca: retrocede derecho, gira a la
    # DERECHA (lo libre), avanza y se endereza. Nunca gira hacia la izquierda ni se
    # acerca al frente mas que distancia_parar
    pasillo = Pasillo(y=10.0, pared_x=25.0)
    a = acomodo(objetivo_frente=5.75)
    t, rumbo_max, frente_min, atras_derecho = 0.0, 0.0, math.inf, False
    while not a.termino() and t < 60.0:
        orden = a.paso(pasillo.rumbo, pasillo.frente(), pasillo.izquierda(),
                       pasillo.derecha(), pasillo.avanzado_cm, t)
        if a.etapa == RECENTRANDO:
            rumbo_max = max(rumbo_max, pasillo.rumbo)
            frente_min = min(frente_min, pasillo.frente())
            if orden[0] < 0 and abs(pasillo.rumbo) < G(3):
                atras_derecho = True
        pasillo.mover(*orden)
        t += DT
    assert a.etapa == TERMINADO
    assert atras_derecho                    # primero hizo lugar adelante
    assert rumbo_max <= G(3)                # nunca hacia la pared de la izquierda
    assert frente_min >= 3.0 - 0.5


# ===== Con pared adelante =====

def test_esquina_llega_al_frente_objetivo():
    pasillo = Pasillo(pared_x=60.0)
    a = acomodo(objetivo_frente=5.75)
    correr(a, pasillo)
    assert a.etapa == TERMINADO and a.aviso == ''
    assert abs(pasillo.frente() - 5.75) <= 1.0


def test_si_se_paso_retrocede():
    pasillo = Pasillo(pared_x=17.25)     # frente en 3
    a = acomodo(objetivo_frente=5.75)
    correr(a, pasillo)
    assert pasillo.avanzado_cm < 0 and abs(pasillo.frente() - 5.75) <= 1.0


def test_llego_torcido_primero_se_endereza():
    pasillo = Pasillo(rumbo=G(10), pared_x=60.0)
    a = acomodo(objetivo_frente=5.75)
    correr(a, pasillo)
    assert a.etapa == TERMINADO and abs(pasillo.rumbo) <= G(5)


def test_nunca_se_acerca_mas_que_distancia_parar():
    pasillo = Pasillo(pared_x=60.0)
    a = acomodo(objetivo_frente=1.0)      # un objetivo absurdo
    correr(a, pasillo)
    assert pasillo.frente() >= 3.0 - 1.0


def test_aprende_la_velocidad_minima():
    pasillo = Pasillo(pared_x=60.0, velocidad_minima=0.03)   # a 0,02 no se mueve
    a = acomodo(objetivo_frente=5.75)
    correr(a, pasillo)
    assert a.velocidad_min >= 0.03 and abs(pasillo.frente() - 5.75) <= 1.0


# ===== Puerta sin eco adelante (marca del costado + encoders) =====

def test_puerta_sin_eco_queda_en_el_medio():
    # puerta a la izquierda entre x=0 y x=40 (medio en 20); el detector la aviso
    # cuando el sensor ya habia pasado el borde (sensor en 43)
    pasillo = Pasillo(x=43 - GEO.costado_adelante, puerta_x=(0.0, 40.0))
    a = acomodo(lado_puerta=IZQUIERDA, ancho=40.0)
    etapas = correr(a, pasillo)
    assert BUSCANDO_BORDE in etapas
    assert a.etapa == TERMINADO and abs(pasillo.x - 20) <= 1.5


def test_puerta_mas_angosta_que_el_tramo_mide_el_ancho_real():
    # puerta de 8 (mas angosta que el tramo de 9,75): se cierra antes, mide 8
    # y avanza lo justo (medio en 4)
    pasillo = Pasillo(x=11 - GEO.costado_adelante, puerta_x=(0.0, 8.0))
    a = acomodo(lado_puerta=IZQUIERDA, ancho=40.0)
    correr(a, pasillo)
    assert a.etapa == TERMINADO and abs(pasillo.x - 4) <= 1.5


def test_sin_ancho_aprendido_va_de_borde_a_borde():
    pasillo = Pasillo(x=43 - GEO.costado_adelante, puerta_x=(0.0, 40.0))
    # Para atras va a la velocidad de partida (no la sube: puede haber pared atras),
    # y de borde a borde son ~60 cm: tarda mas que los 30 s de partida.
    a = acomodo(lado_puerta=IZQUIERDA, ancho=None, p={'tiempo_max_s': 60.0})
    correr(a, pasillo)
    assert a.etapa == TERMINADO and abs(pasillo.x - 20) <= 1.5


# ===== Pegado a un costado =====

def test_pegado_a_la_pared_se_recentra():
    pasillo = Pasillo(y=10.0, pared_x=25.0)     # izquierda mide 3: pegado
    a = acomodo(objetivo_frente=5.75)
    etapas = correr(a, pasillo)
    assert RECENTRANDO in etapas
    assert a.etapa == TERMINADO and a.aviso == ''
    assert pasillo.izquierda() >= costado_necesario(parametros(), GEO) - 1
    assert abs(pasillo.rumbo) <= G(5)
    assert abs(pasillo.frente() - 5.75) <= 1.0


def test_si_no_logra_recentrarse_acepta_y_avisa():
    pasillo = Pasillo(y=10.0, pared_x=60.0)
    a = acomodo(objetivo_frente=5.75, p={'max_recentrados': 0})
    correr(a, pasillo)
    assert a.etapa == TERMINADO and 'pared' in a.aviso


def test_se_acaba_el_tiempo_acepta_y_avisa():
    # No se mueve nunca y no puede saberlo (ve_si_se_mueve=False): lo corta el tiempo.
    # (Si pudiera saberlo, antes lo corta "trabado": ver las pruebas de mas abajo.)
    pasillo = Pasillo(pared_x=60.0, velocidad_minima=1.0)
    a = acomodo(objetivo_frente=5.75, p={'tiempo_max_s': 5.0}, ve_si_se_mueve=False)
    correr(a, pasillo)
    assert a.etapa == TERMINADO and 'tiempo' in a.aviso


# ===== ADELANTE =====

def test_adelante_solo_se_endereza_y_verifica():
    pasillo = Pasillo(rumbo=G(8))
    a = acomodo()
    correr(a, pasillo)
    assert a.etapa == TERMINADO and pasillo.avanzado_cm == 0.0 and abs(pasillo.rumbo) <= G(5)


# ===== Trabado (Gazebo 01/12: retrocedia contra una pared que no ve) =====

class PasilloConParedAtras(Pasillo):
    """Como Pasillo, pero el robot no puede pasar de x_min (pared atras, sin sensor)."""

    def __init__(self, x_min, **kw):
        super().__init__(**kw)
        self.x_min = x_min

    def mover(self, avance, giro):
        x, avanzado = self.x, self.avanzado_cm
        super().mover(avance, giro)
        if self.x < self.x_min:          # choca: no se mueve, pero el "tiempo x vel" sigue
            self.x = x
            self.avanzado_cm = avanzado + avance * DT * 100


def test_sin_encoders_retrocediendo_contra_una_pared_deja_de_empujar():
    # Quiere el frente en 40 pero atras hay pared: el frente queda en ~25 y no cambia
    pasillo = PasilloConParedAtras(x_min=0.0, pared_x=40.0)
    a = acomodo(objetivo_frente=40.0, con_encoders=False)
    correr(a, pasillo, segundos=10.0)
    assert a.termino()
    assert 'trabado' in a.aviso


def test_sin_encoders_ni_eco_adelante_no_inventa_que_esta_trabado():
    # Puerta sin eco y sin encoders: nada dice si se mueve, asi que no corta por trabado
    pasillo = Pasillo(pared_x=None, puerta_x=(-30.0, 10.0))
    a = acomodo(lado_puerta=IZQUIERDA, ancho=40.0, con_encoders=False)
    correr(a, pasillo, segundos=20.0)
    assert 'trabado' not in a.aviso


def test_con_encoders_que_no_cambian_tambien_ve_que_esta_trabado():
    # Contra la pared los encoders (de verdad) dicen 0: tambien es trabado
    pasillo = PasilloConParedAtras(x_min=0.0, pared_x=40.0)
    pasillo.mover = lambda avance, giro: None          # no se mueve y los encoders no suman
    a = acomodo(objetivo_frente=40.0)
    correr(a, pasillo, segundos=10.0)
    assert a.termino() and 'trabado' in a.aviso


def test_para_atras_contra_una_pared_no_sube_la_velocidad():
    # No empuja la pared mas fuerte (recalienta los motores): corta a la velocidad de partida
    pasillo = PasilloConParedAtras(x_min=0.0, pared_x=40.0)
    a = acomodo(objetivo_frente=40.0, con_encoders=False)
    t = 0.0
    while not a.termino() and t < 10.0:
        orden = a.paso(pasillo.rumbo, pasillo.frente(), pasillo.izquierda(),
                       pasillo.derecha(), pasillo.avanzado_cm, t)
        pasillo.mover(*orden)
        t += DT
    assert 'trabado' in a.aviso
    assert a.velocidad_min == parametros().velocidad_min_inicial
    assert t < 3.0                                    # se dio cuenta rapido


# ===== Robot real 04/12: sigue de largo despues de mandar 0 =====

class PasilloConInercia(Pasillo):
    """La velocidad real sigue a la pedida con retraso (tau_s): despues de mandar 0
    sigue de largo ~velocidad x tau (a 0,15 m/s y 0,4 s, ~6 cm), como el robot real.
    velocidad_inicial: llega rodando del pasillo."""

    def __init__(self, tau_s=0.4, velocidad_inicial=0.0, **kw):
        super().__init__(**kw)
        self.tau_s = tau_s
        self.v = velocidad_inicial

    def mover(self, avance, giro):
        self.v += (avance - self.v) * DT / self.tau_s
        super().mover(self.v, giro)


def parametros_reales(**cambios):
    """Como partida.yaml del robot real (04/12)."""
    valores = dict(tolerancia_cm=5.0, velocidad_max=0.15, velocidad_min_inicial=0.12,
                   paso_velocidad=0.01, ganancia=0.01, frenado_cm=6.0, espera_quieto_max_s=2.0)
    valores.update(cambios)
    return valores


def correr_contando(acomodo, pasillo, segundos=30.0):
    """Corre y cuenta las veces que cambia de adelante a atras (el vaiven)."""
    t, signo, cambios, frente_min = 0.0, 0, 0, math.inf
    while not acomodo.termino() and t < segundos:
        orden = acomodo.paso(pasillo.rumbo, pasillo.frente(), pasillo.izquierda(),
                             pasillo.derecha(), pasillo.avanzado_cm, t)
        if abs(orden[0]) > 0.01:
            nuevo = 1 if orden[0] > 0 else -1
            cambios += signo != 0 and nuevo != signo
            signo = nuevo
        pasillo.mover(*orden)
        frente_min = min(frente_min, pasillo.frente())
        t += DT
    return cambios, frente_min


def test_con_inercia_y_frenado_llega_sin_ir_y_venir():
    pasillo = PasilloConInercia(pared_x=70.0)
    a = acomodo(objetivo_frente=20.0, p=parametros_reales())
    cambios, frente_min = correr_contando(a, pasillo)
    assert a.etapa == TERMINADO and a.aviso == ''
    assert abs(pasillo.frente() - 20.0) <= 5.0
    assert cambios <= 1 and frente_min > 3.0


def test_si_se_paso_retrocede_con_inercia():
    pasillo = PasilloConInercia(pared_x=14.25 + 8.0)     # frente en 8: le faltan 12 para atras
    a = acomodo(objetivo_frente=20.0, p=parametros_reales())
    correr_contando(a, pasillo)
    assert a.etapa == TERMINADO and abs(pasillo.frente() - 20.0) <= 5.0


def test_llega_rodando_espera_quieto_antes_de_enderezarse():
    """Robot real 04/12: empezaba a enderezarse con las ruedas todavia andando."""
    pasillo = PasilloConInercia(pared_x=70.0, rumbo=G(10), velocidad_inicial=0.3)
    a = acomodo(objetivo_frente=20.0, p=parametros_reales())
    assert a.etapa == 'esperando_quieto'
    t = 0.0
    while a.etapa == 'esperando_quieto' and t < 5:
        orden = a.paso(pasillo.rumbo, pasillo.frente(), pasillo.izquierda(),
                       pasillo.derecha(), pasillo.avanzado_cm, t)
        assert orden == (0.0, 0.0)                    # frenado mientras espera
        pasillo.mover(*orden)
        t += DT
    assert abs(pasillo.v) < 0.02                      # recien quieto empieza a enderezarse
    assert t < 2.0 + DT                               # y no espera mas que espera_quieto_max_s


def test_con_frenado_nunca_se_acerca_mas_que_distancia_parar():
    pasillo = PasilloConInercia(pared_x=70.0)
    a = acomodo(objetivo_frente=1.0, p=parametros_reales())   # un objetivo absurdo
    _, frente_min = correr_contando(a, pasillo)
    assert frente_min >= 3.0


def test_tolerancia_grande_gira_donde_llego_sin_moverse():
    """Robot real 04/12: llegaba a 9-17 cm del frente con objetivo 22 y, con tolerancia
    5, iba y volvia 5-10 s. Con 12 gira donde llego."""
    pasillo = PasilloConInercia(pared_x=14.25 + 12.0)    # frente en 12
    a = acomodo(objetivo_frente=22.0, p=parametros_reales(tolerancia_cm=12.0))
    cambios, _ = correr_contando(a, pasillo)
    assert a.etapa == TERMINADO and a.aviso == ''
    assert abs(pasillo.avanzado_cm) < 1.0 and cambios == 0


def test_tolerancia_grande_nunca_acepta_menos_de_lo_que_deja_girar():
    p = parametros(**parametros_reales(tolerancia_cm=12.0))
    minimo = frente_minimo_para_girar(p, GEO)
    pasillo = PasilloConInercia(pared_x=14.25 + minimo - 2.0)   # 2 cm mas cerca del minimo
    a = acomodo(objetivo_frente=minimo, p=parametros_reales(tolerancia_cm=12.0))
    correr_contando(a, pasillo)
    assert a.etapa == TERMINADO
    assert pasillo.frente() >= minimo - 0.5
