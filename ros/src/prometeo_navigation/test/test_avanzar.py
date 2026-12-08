# Pruebas de avanzar por el pasillo (avanzar.py). Sin robot y sin simulador.
# Correr con: source install/setup.bash && python3 -m pytest src/prometeo_navigation/test

import math

import pytest

from prometeo_navigation.acomodar import ParametrosAcomodo
from prometeo_navigation.avanzar import (
    ACOMODANDO, CALLEJON, ESPERANDO, LIBERANDO, MIRAR_ALREDEDOR, SIN_SENSORES,
    AnchoAprendido, Atascado, Avanzar, Distancia, ParametrosAvance, SeguidorDePared,
    centrar_con_imu, firmware_centrando, rumbo_deseado, velocidad_de_avance)
from prometeo_navigation.giro import ParametrosGiro
from prometeo_navigation.maniobras import Geometria

G = math.radians
DT = 0.05
GEO = Geometria(frente_adelante=14.25, costado_al_costado=7.0, costado_adelante=10.25)
INF = math.inf


def parametros(**cambios):
    valores = dict(
        velocidad=0.12, velocidad_min=0.04, distancia_parar_cm=3.0, frenar_sin_ancho_cm=40.0,
        pared_max_firmware_cm=50.0, ganancia_seguir=0.02, ganancia_seguir_d=0.05,
        giro_max_seguir=0.3, lecturas_ancho=10, variacion_ancho_cm=2.0,
        frente_testigo_max_cm=200.0, tramo_testigo_cm=20.0, tolerancia_testigo=0.3,
        ventana_atascado_s=1.0, movimiento_minimo_cm=1.0, despegue_cm=5.0,
        max_intentos_atascado=3)
    valores.update(cambios)
    return ParametrosAvance(**valores)


PA = ParametrosAcomodo(
    tolerancia_cm=1.0, velocidad_max=0.04, velocidad_min_inicial=0.02, paso_velocidad=0.005,
    ganancia=0.01, lecturas_mediana=5, espera_quieto_s=0.3, sin_moverse_s=0.5,
    tiempo_max_s=30.0, distancia_parar_cm=3.0, costado_minimo_cm=4.0,
    radio_giro_cm=math.hypot(13.5, 8.0), margen_giro_cm=2.0, angulo_recentrar=G(30),
    max_recentrados=2, umbral_abierto_sin_ancho_cm=40.0)
PG = ParametrosGiro(
    tolerancia=G(5), tolerancia_aceptable=G(15), espera_quieto_s=0.3, max_correcciones=3,
    factor_suave=0.5, ganancia=2.0, giro_min=0.35, giro_max=0.9, margen_media_vuelta=G(20),
    sin_moverse=G(2), sin_moverse_s=0.5, despegue_cm=3.0, velocidad_despegue=0.05,
    tiempo_max_despegue_s=2.0, max_despegues=2, sacudida=G(12), max_sacudidas=2,
    tiempo_max_s=15.0)


def avanzar(p=None, ancho=None):
    return Avanzar(p or parametros(), GEO, PA, PG, ancho or AnchoAprendido(10, 2.0, GEO),
                   0.0, 13.0, 0.0)


class Pista:
    """Pasillo a lo largo de x. pared_izq / pared_der: a que y estan (None = no hay).
    pared_x: pared adelante. traba_x: no puede pasar de ahi (rueda enganchada)."""

    def __init__(self, x=0.0, y=0.0, rumbo=0.0, pared_izq=20.0, pared_der=-20.0,
                 pared_x=None, traba_x=None, encoders=True, factor_encoders=1.0):
        self.x, self.y, self.rumbo = x, y, rumbo
        self.pared_izq, self.pared_der, self.pared_x = pared_izq, pared_der, pared_x
        self.traba_x = traba_x
        self.encoders = encoders
        self.factor_encoders = factor_encoders
        self._enc = 0.0

    def frente(self):
        return INF if self.pared_x is None else self.pared_x - self.x - GEO.frente_adelante

    def izquierda(self):
        return INF if self.pared_izq is None else self.pared_izq - self.y - GEO.costado_al_costado

    def derecha(self):
        return INF if self.pared_der is None else self.y - self.pared_der - GEO.costado_al_costado

    def mover(self, avance, giro):
        cm = avance * DT * 100
        nuevo_x = self.x + cm * math.cos(self.rumbo)
        if self.traba_x is not None and nuevo_x > self.traba_x and cm > 0:
            self._enc += cm * self.factor_encoders * 0     # trabado: no avanza
        else:
            self.x = nuevo_x
            self.y += cm * math.sin(self.rumbo)
            self._enc += cm * self.factor_encoders
        self.rumbo += giro * DT

    def leer_encoders(self):
        if not self.encoders:
            return None
        valor, self._enc = self._enc, 0.0
        return valor


def correr(a, pista, segundos=20.0, hasta=None):
    t = 0.0
    while t < segundos and a.etapa != ESPERANDO:
        orden = a.paso(pista.rumbo, pista.frente(), pista.izquierda(), pista.derecha(),
                       pista.leer_encoders(), t, DT)
        pista.mover(*orden)
        t += DT
        if hasta and hasta(a, pista):
            break
    return t


# ===== Velocidad =====

def test_lejos_va_a_velocidad_normal():
    assert velocidad_de_avance(INF, 40, parametros()) == 0.12


def test_desde_un_ancho_de_la_pared_frena_de_a_poco():
    v = velocidad_de_avance(20, 40, parametros())
    assert 0.04 <= v < 0.12


def test_en_distancia_parar_no_avanza():
    assert velocidad_de_avance(3, 40, parametros()) == 0.0
    assert velocidad_de_avance(None, 40, parametros()) == 0.0


def test_frena_segun_lo_aprendido():
    # en un pasillo de 60 empieza a frenar antes que en uno de 40
    assert velocidad_de_avance(50, 60, parametros()) < velocidad_de_avance(50, 40, parametros())


# ===== Ancho =====

def test_aprende_el_ancho_con_lecturas_estables():
    ancho = AnchoAprendido(10, 2.0, GEO)
    for _ in range(10):
        ancho.medir(13, 13)
    assert ancho.valor == 40


def test_no_aprende_con_lecturas_que_varian():
    ancho = AnchoAprendido(10, 2.0, GEO)
    for i in range(10):
        ancho.medir(13 + (i % 2) * 5, 13)
    assert ancho.valor is None


def test_falta_una_pared_no_aprende_pero_conserva_el_ultimo():
    ancho = AnchoAprendido(10, 2.0, GEO)
    for _ in range(10):
        ancho.medir(13, 13)
    for _ in range(10):
        ancho.medir(INF, 13)
    assert ancho.valor == 40


# ===== Seguir la pared =====

def test_con_dos_paredes_cerca_centra_el_firmware():
    assert firmware_centrando(13, 13, parametros())
    assert SeguidorDePared(parametros()).giro(10, 16, 13, 0.0) == 0.0


def test_una_sola_pared_lejos_se_acerca():
    assert SeguidorDePared(parametros()).giro(20, INF, 13, 0.0) > 0      # a la izquierda


def test_una_sola_pared_cerca_se_aleja():
    assert SeguidorDePared(parametros()).giro(8, INF, 13, 0.0) < 0


def test_pared_a_la_derecha_lejos_se_acerca_a_la_derecha():
    assert SeguidorDePared(parametros()).giro(INF, 20, 13, 0.0) < 0


def test_dos_paredes_lejos_va_al_medio():
    assert SeguidorDePared(parametros()).giro(60, 80, 13, 0.0) < 0       # mas lejos la derecha


def test_sin_paredes_no_corrige():
    assert SeguidorDePared(parametros()).giro(INF, INF, 13, 0.0) == 0.0


def test_pared_lejana_de_un_cruce_no_se_sigue():
    # entrando a un cruce: los costados ven paredes lejanas (88 y 115): no corrige
    p = parametros(costado_max_pasillo_cm=60.0)
    assert SeguidorDePared(p).giro(88, 115, 13, 0.0) == 0.0


def test_un_lado_lejano_se_guia_con_el_otro():
    # izquierda cerca (20), derecha a 115 (cruce): sigue la izquierda, no va "al medio"
    p = parametros(costado_max_pasillo_cm=60.0)
    assert SeguidorDePared(p).giro(20, 115, 13, 0.0) > 0
    assert SeguidorDePared(p).giro(8, 115, 13, 0.0) < 0


def test_zona_abierta_sigue_la_pared_sin_chocarla():
    # pared solo a la izquierda, arranca torcido 5 grados hacia ella
    pista = Pista(y=0.0, rumbo=G(5), pared_der=None)
    a = avanzar()
    correr(a, pista, segundos=15.0)
    assert pista.izquierda() > 6 and abs(pista.izquierda() - 13) < 4


# ===== Distancia =====

def test_distancia_con_encoders():
    assert Distancia(parametros()).paso(2.0, 3.0, INF) == 2.0


def test_sin_encoders_usa_lo_mandado_y_avisa():
    d = Distancia(parametros())
    assert d.paso(None, 3.0, INF) == 3.0 and 'tiempo' in d.aviso


def test_sin_encoders_avisa_una_sola_vez_y_avisa_cuando_vuelven():
    d = Distancia(parametros())
    d.paso(None, 3.0, INF)
    d.aviso = ''                 # el Avanzar lo pasa al panel y lo borra
    d.paso(None, 3.0, INF)
    assert d.aviso == ''         # sigue sin encoders: no repite
    d.paso(2.0, 3.0, INF)
    assert 'volvieron' in d.aviso


def test_encoders_que_no_coinciden_con_el_frente_se_corrigen():
    d = Distancia(parametros())
    total = d.paso(0.0, 0.0, 100.0)
    frente = 100.0
    for _ in range(10):          # los encoders dicen 4 por paso, el frente baja 2
        frente -= 2
        total += d.paso(4.0, 0.0, frente)
    assert 'desconfiables' in d.aviso
    assert abs(total - 20) < 4.5


def test_eco_suelto_del_frente_despues_de_un_giro_no_mueve_la_posicion():
    # 04/12 15:31: recien girado, el frente alternaba entre dos ecos (142 y 87) con las
    # ruedas casi quietas: corregia 55 cm y el mapeo anotaba un lugar que no existia
    d = Distancia(parametros(lecturas_testigo=5, correccion_max_testigo_cm=15.0))
    total = 0.0
    for frente in (142, 142, 87, 139, 134, 71, 59, 60, 61, 61, 60, 61):
        total += d.paso(0.5, 0.0, float(frente))
    assert abs(total - 6.0) < 1e-9          # solo lo de los encoders


def test_correccion_grande_es_ruido_y_avisa_frente_dudoso():
    d = Distancia(parametros(correccion_max_testigo_cm=15.0))
    d.paso(0.0, 0.0, 142.0)
    assert d.paso(0.0, 0.0, 87.0) == 0.0
    assert 'dudoso' in d.aviso


def test_con_mediana_sigue_corrigiendo_lo_que_si_es_real():
    d = Distancia(parametros(lecturas_testigo=5, correccion_max_testigo_cm=15.0))
    total, frente = 0.0, 100.0
    for _ in range(20):          # los encoders dicen 1 por paso, el frente baja 2
        frente -= 2
        total += d.paso(1.0, 0.0, frente)
    assert 'desconfiables' in d.aviso
    assert total > 1.0 * 20 + 8


# ===== Pared sin aviso =====

def test_llega_a_la_pared_sin_aviso_y_pide_mirar_alrededor():
    pista = Pista(pared_x=60.0)
    a = avanzar()
    correr(a, pista)
    assert a.etapa == ESPERANDO and MIRAR_ALREDEDOR in a.eventos
    assert pista.frente() >= 3.0 - 0.7


# ===== Atascado =====

def test_atascado_se_libera_y_sigue():
    # una rueda se engancha en x=30; al retroceder y reacomodarse se suelta
    pista = Pista(traba_x=30.0)
    a = avanzar()
    vio = set()

    def liberado(av, pi):
        vio.add(av.etapa)
        if av.etapa == LIBERANDO:
            pi.traba_x = None
        return pi.x > 60
    correr(a, pista, segundos=60.0, hasta=liberado)
    assert LIBERANDO in vio and ACOMODANDO in vio
    assert pista.x > 60 and CALLEJON not in a.eventos


def test_frente_sin_eco_pegado_a_la_pared_retrocede():
    # venia acercandose (20, 12, 6) y de golpe sin eco: no es libre, esta pegado
    a = avanzar(parametros(frente_pegado_cm=15.0))
    t = 0.0
    for frente in (20.0, 12.0, 6.0, INF):
        a.paso(0.0, frente, 20.0, 20.0, 0.5, t, DT)
        t += DT
    assert a.etapa == LIBERANDO and any('pegado' in x for x in a.avisos)


def test_frente_sin_eco_desde_lejos_es_libre():
    a = avanzar(parametros(frente_pegado_cm=15.0))
    t = 0.0
    for frente in (80.0, 60.0, INF, INF):
        a.paso(0.0, frente, 20.0, 20.0, 0.5, t, DT)
        t += DT
    assert a.etapa != LIBERANDO


def test_un_eco_perdido_cerca_de_la_pared_no_retrocede():
    # El HC-SR04 real pierde UN eco con la pared a 12 cm: con segundos_pegado no es pegado
    a = avanzar(parametros(frente_pegado_cm=15.0, segundos_pegado=0.25))
    t = 0.0
    for frente in (20.0, 12.0, INF, 11.5, 11.0):
        a.paso(0.0, frente, 20.0, 20.0, 0.5, t, DT)
        t += DT
    assert a.etapa != LIBERANDO and not any('pegado' in x for x in a.avisos)


def test_sin_eco_seguido_cerca_de_la_pared_si_retrocede():
    a = avanzar(parametros(frente_pegado_cm=15.0, segundos_pegado=0.25))
    t = 0.0
    a.paso(0.0, 8.0, 20.0, 20.0, 0.5, t, DT)
    while t < 1.0 and a.etapa != LIBERANDO:
        t += DT
        a.paso(0.0, INF, 20.0, 20.0, 0.5, t, DT)
    assert a.etapa == LIBERANDO and any('pegado' in x for x in a.avisos)
    assert t >= 0.25


def test_encoders_que_faltan_no_es_atascado():
    # Sin pared adelante y los encoders llegan a los saltos (la red): suman poco, pero
    # como faltaron no decide
    at = Atascado(parametros())
    t = 0.0
    atascado = False
    for i in range(100):
        encoders = 0.1 if i % 3 == 0 else None
        atascado |= at.paso(True, encoders, INF, t)
        t += DT
    assert not atascado


def test_encoders_que_llegan_y_no_suman_si_es_atascado():
    at = Atascado(parametros())
    t = 0.0
    atascado = False
    for _ in range(100):
        atascado |= at.paso(True, 0.0, INF, t)
        t += DT
    assert atascado


def test_frenado_por_la_placa_no_es_atascado():
    # La placa freno (FAILSAFE / freno de pared): no avanza, pero no esta trabado
    at = Atascado(parametros())
    t = 0.0
    atascado = False
    for _ in range(100):
        atascado |= at.paso(True, 0.0, INF, t, frenado=True)
        t += DT
    assert not atascado


def test_frenado_por_la_placa_reinicia_la_ventana():
    # Frenado a mitad de la ventana: cuenta de nuevo desde que la placa suelta
    p = parametros()
    at = Atascado(p)
    t = 0.0
    for _ in range(int(0.8 / DT)):
        assert not at.paso(True, 0.0, INF, t)
        t += DT
    assert not at.paso(True, 0.0, INF, t, frenado=True)
    t += DT
    decidio = None
    while t < 5.0:
        if at.paso(True, 0.0, INF, t):
            decidio = t
            break
        t += DT
    assert decidio is not None and decidio >= 0.8 + p.ventana_atascado_s


def test_trabado_de_verdad_avisa_callejon():
    pista = Pista(traba_x=30.0)
    a = avanzar()
    correr(a, pista, segundos=120.0)
    assert a.etapa == ESPERANDO and CALLEJON in a.eventos
    assert a.intentos == 4


def test_encoder_roto_pero_el_frente_baja_no_es_atascado():
    at = Atascado(parametros())
    frente = 100.0
    t = 0.0
    atascado = False
    for _ in range(60):
        frente -= 0.5
        atascado |= at.paso(True, 0.0, frente, t)
        t += DT
    assert not atascado


def test_frente_clavado_pero_las_ruedas_suman_mucho_no_es_atascado():
    # Robot real 03/12 16:57:08: frente fijo en 61 y las ruedas sumaron 36 cm
    at = Atascado(parametros(encoders_seguro_cm=10.0))
    t = 0.0
    atascado = False
    for _ in range(int(1.5 / DT)):              # 1.5 ventanas
        atascado |= at.paso(True, 1.0, 61.0, t)  # 1 cm por vuelta
        t += DT
    assert not atascado


def test_frente_clavado_y_ruedas_que_suman_muchas_ventanas_si_es_atascado():
    # Puede ser ruedas patinando contra algo: despues de max_contradicciones le cree al frente
    at = Atascado(parametros(encoders_seguro_cm=10.0, max_contradicciones=3))
    t = 0.0
    decidio = None
    while t < 10.0:
        if at.paso(True, 1.0, 61.0, t):
            decidio = t
            break
        t += DT
    assert decidio is not None and decidio >= 3 * 1.0 - DT


def test_frente_clavado_y_ruedas_que_suman_poco_es_atascado():
    at = Atascado(parametros(encoders_seguro_cm=10.0))
    t = 0.0
    atascado = False
    for _ in range(int(1.5 / DT)):
        atascado |= at.paso(True, 0.1, 61.0, t)
        t += DT
    assert atascado


# ===== Sin sensores =====

def test_sin_ultrasonidos_frena_y_espera():
    a = avanzar()
    assert a.paso(0.0, None, None, None, 0.0, 0.0, DT) == (0.0, 0.0)
    assert a.etapa == SIN_SENSORES and a.avisos
    orden = a.paso(0.0, INF, 13, 13, 0.0, 0.1, DT)
    assert orden[0] > 0      # volvieron: sigue solo


def test_sin_ultrasonidos_mientras_se_libera_sigue_liberandose():
    # Robot real 03/12 12:49:47: se corto el wifi mientras retrocedia de una trabada;
    # al volver los datos el mover se cerraba (AttributeError _avanzado_al_liberar)
    a = avanzar()
    a._empezar_a_liberarse()
    assert a.etapa == LIBERANDO
    a.paso(0.0, 30.0, 20, 20, -1.0, 0.05, DT)            # retrocede 1 cm
    assert a.paso(0.0, None, None, None, None, 0.10, DT) == (0.0, 0.0)
    assert a.etapa == SIN_SENSORES
    orden = a.paso(0.0, 30.0, 20, 20, None, 20.0, DT)    # 20 s despues vuelven
    assert a.etapa == LIBERANDO and orden[0] < 0         # sigue retrocediendo, no se rompe


def test_en_un_cruce_las_paredes_lejanas_no_pisan_el_ancho():
    # Gazebo 01/12: en el cruce los costados veian 86 y 116 cm y aprendio ancho ~220
    ancho = AnchoAprendido(10, 2.0, GEO, costado_max_cm=50.0)
    for _ in range(10):
        ancho.medir(13, 13)
    for _ in range(20):
        ancho.medir(86, 116)
    assert ancho.valor == 40


def test_en_el_lugar_usa_el_ancho_del_pasillo_anterior():
    # Un costado se abre a una pared a 40 cm (cerca del tope): igual no es pasillo
    ancho = AnchoAprendido(10, 2.0, GEO, costado_max_cm=50.0, salto_cm=15.0)
    for _ in range(10):
        ancho.medir(13, 13)
    for _ in range(20):
        ancho.medir(40, 13)                # 40 + 13 + 14 = 67: salto de 27 sobre 40
    assert ancho.valor == 40


def test_un_pasillo_mas_angosto_si_se_aprende():
    ancho = AnchoAprendido(10, 2.0, GEO, costado_max_cm=50.0, salto_cm=15.0)
    for _ in range(10):
        ancho.medir(13, 13)
    for _ in range(10):
        ancho.medir(8, 8)
    assert ancho.valor == 30


def test_en_el_pasillo_nuevo_aprende_aunque_sea_mas_ancho():
    ancho = AnchoAprendido(10, 2.0, GEO, costado_max_cm=50.0, salto_cm=15.0)
    for _ in range(10):
        ancho.medir(13, 13)                # pasillo de 40
    ancho.nuevo_pasillo()                  # salio por una salida
    for _ in range(10):
        ancho.medir(23, 23)                # pasillo de 60
    assert ancho.valor == 60


def test_en_el_pasillo_nuevo_hasta_aprender_usa_el_anterior():
    ancho = AnchoAprendido(10, 2.0, GEO, costado_max_cm=50.0, salto_cm=15.0)
    for _ in range(10):
        ancho.medir(13, 13)
    ancho.nuevo_pasillo()
    for _ in range(5):
        ancho.medir(23, 23)                # todavia no alcanza para aprender
    assert ancho.valor == 40


# ===== Robot real 04/12: arrancaba muy fuerte =====

def test_rampa_arranca_despacio_y_sube_hasta_la_velocidad():
    a = avanzar(parametros(velocidad=0.25, velocidad_min=0.15, rampa_s=1.0))
    ordenes, v = [], 0.0
    for t in range(30):                       # encoders que suman lo mandado: se esta moviendo
        v = a.paso(0.0, math.inf, 13.0, 13.0, v * DT * 100, t * DT, DT)[0]   # sin pared adelante
        ordenes.append(v)
    assert math.isclose(ordenes[0], 0.15)                       # sale a velocidad_min
    assert 0.15 < ordenes[10] < 0.25                            # a los 0,5 s, en el medio
    assert math.isclose(ordenes[-1], 0.25)                      # al segundo, la del pasillo
    assert all(b >= a_ - 1e-9 for a_, b in zip(ordenes, ordenes[1:]))   # nunca baja


def test_sin_rampa_sale_directo():
    a = avanzar(parametros(velocidad=0.25, velocidad_min=0.15))
    assert math.isclose(a.paso(0.0, math.inf, 13.0, 13.0, 0.0, 0.0, DT)[0], 0.25)


# ===== Centrar con la IMU (08/12) =====

IMU = dict(ganancia_rumbo=0.02, giro_max_rumbo=0.3, centrado_grados_por_cm=0.8,
           centrado_max_grados=12.0, centrado_zona_muerta_cm=2.0, costado_max_pasillo_cm=60.0)


def test_en_el_medio_y_torcido_vuelve_al_cardinal_en_proporcion():
    p = parametros(**IMU)
    # torcido a la derecha (rumbo negativo): gira a la izquierda (+), el doble con el doble
    assert centrar_con_imu(G(-5), 0.0, 20, 20, 13, p) == pytest.approx(0.1)
    assert centrar_con_imu(G(-10), 0.0, 20, 20, 13, p) == pytest.approx(0.2)
    assert centrar_con_imu(G(10), 0.0, 20, 20, 13, p) == pytest.approx(-0.2)


def test_muy_torcido_gira_con_tope():
    assert centrar_con_imu(G(-20), 0.0, 20, 20, 13, parametros(**IMU)) == pytest.approx(0.3)


def test_cruzando_180_va_por_el_camino_corto():
    # mira al oeste (180) y la IMU marca -175: esta 5 grados a la izquierda, gira a la derecha
    assert centrar_con_imu(G(-175), G(180), 20, 20, 13, parametros(**IMU)) == pytest.approx(-0.1)


def test_pegado_a_la_izquierda_apunta_un_poco_a_la_derecha():
    # 15:32: izquierda 4, derecha 44: corrido 20 cm -> apunta 12 grados (el tope) a la derecha
    p = parametros(**IMU)
    assert math.degrees(rumbo_deseado(0.0, 4, 44, 13, p)) == pytest.approx(-12)
    assert centrar_con_imu(0.0, 0.0, 4, 44, 13, p) == pytest.approx(-0.24)


def test_corrido_poco_apunta_poco_y_casi_al_medio_derecho():
    p = parametros(**IMU)
    assert math.degrees(rumbo_deseado(0.0, 16, 24, 13, p)) == pytest.approx(-3.2)  # 4 cm
    assert rumbo_deseado(0.0, 19.5, 20.5, 13, p) == 0.0                           # zona muerta


def test_una_sola_pared_se_mantiene_a_su_distancia():
    p = parametros(**IMU)
    # solo pared derecha, a 5 cm (quiere 13): se aleja, apunta a la izquierda
    assert math.degrees(rumbo_deseado(0.0, INF, 5, 13, p)) == pytest.approx(6.4)
    # el costado abierto de un cruce (mas de costado_max_pasillo_cm) no cuenta
    assert math.degrees(rumbo_deseado(0.0, 90, 5, 13, p)) == pytest.approx(6.4)


def test_sin_paredes_mira_al_cardinal():
    assert rumbo_deseado(G(90), INF, INF, 13, parametros(**IMU)) == G(90)


def correr_con_imu(a, pista, segundos, con_imu=True):
    t = 0.0
    while t < segundos and a.etapa != ESPERANDO:
        orden = a.paso(pista.rumbo, pista.frente(), pista.izquierda(), pista.derecha(),
                       pista.leer_encoders(), t, DT,
                       rumbo_imu=pista.rumbo if con_imu else None)
        pista.mover(*orden)
        t += DT


def test_sale_torcido_de_un_giro_y_se_endereza_con_la_imu():
    # 13:33: salio del 6 diez grados torcido y siguio asi todo el pasillo
    pista = Pista(rumbo=G(-10), pared_izq=None, pared_der=None)
    correr_con_imu(avanzar(parametros(**IMU)), pista, 3.0)
    assert abs(math.degrees(pista.rumbo)) < 1


def test_pegado_y_torcido_hacia_la_pared_termina_derecho_y_al_medio():
    # 15:32: torcido 26 grados hacia una pared y cerca de ella. A la velocidad real (0.26)
    pista = Pista(y=-12.0, rumbo=G(-26), pared_izq=33.0, pared_der=-33.0)
    correr_con_imu(avanzar(parametros(velocidad=0.26, **IMU)), pista, 8.0)
    assert abs(pista.y) < 3
    assert abs(math.degrees(pista.rumbo)) < 3


def test_sin_imu_usa_el_seguidor_de_antes():
    p = parametros(**IMU)
    a, b = avanzar(p), avanzar(p)
    con = a.paso(G(-10), INF, 40, 20, 0.0, 0.0, DT, rumbo_imu=None)
    sin = b.paso(G(-10), INF, 40, 20, 0.0, 0.0, DT)
    assert con == sin


def test_con_la_ganancia_en_0_usa_el_seguidor_de_antes():
    apagado = parametros(**dict(IMU, ganancia_rumbo=0.0))
    a, b = avanzar(apagado), avanzar(apagado)
    assert (a.paso(G(-10), INF, 40, 20, 0.0, 0.0, DT, rumbo_imu=G(-10))
            == b.paso(G(-10), INF, 40, 20, 0.0, 0.0, DT))


# ===== Frenar antes de la pared (08/12) =====

def test_frena_con_la_pared_a_20_y_pide_mirar_alrededor():
    # callejon: antes frenaba recien a distancia_parar (3 cm)
    p = parametros(parar_avance_cm=20.0, lecturas_parar=3)
    a = avanzar(p)
    pista = Pista(pared_x=80.0)
    correr(a, pista)
    assert a.etapa == ESPERANDO and MIRAR_ALREDEDOR in a.eventos
    assert 15.0 <= pista.frente() <= 20.0
    assert any('pared adelante a' in aviso for aviso in a.avisos)


def test_una_lectura_suelta_del_frente_no_frena():
    # 15:29: hubo 23 lecturas sueltas por debajo de 20 en medio de los pasillos
    a = avanzar(parametros(parar_avance_cm=20.0, lecturas_parar=3))
    for i, frente in enumerate([80, 80, 8, 79, 78, 9, 77]):
        a.paso(0.0, frente, 13, 13, 0.5, i * DT, DT)
    assert a.etapa != ESPERANDO and not a.eventos


def test_dos_lecturas_seguidas_cerca_si_frenan():
    a = avanzar(parametros(parar_avance_cm=20.0, lecturas_parar=3))
    for i, frente in enumerate([30, 25, 19, 18]):
        a.paso(0.0, frente, 13, 13, 0.5, i * DT, DT)
    assert a.etapa == ESPERANDO and MIRAR_ALREDEDOR in a.eventos


def test_sin_eco_adelante_no_frena():
    a = avanzar(parametros(parar_avance_cm=20.0, lecturas_parar=3))
    for i in range(5):
        a.paso(0.0, INF, 13, 13, 0.5, i * DT, DT)
    assert a.etapa != ESPERANDO


def test_con_parar_avance_en_0_frena_como_antes():
    a = avanzar(parametros(parar_avance_cm=0.0))
    pista = Pista(pared_x=80.0)
    correr(a, pista)
    assert pista.frente() <= 3.0 + 1


VENIA = dict(parar_avance_cm=20.0, lecturas_parar=3, parar_venia_cm=45.0, parar_venia_s=0.5)


def test_eco_falso_que_salta_de_63_a_17_no_frena():
    # 16:38:01: salia de la media vuelta del callejon con el pasillo libre (63 cm) y el
    # frente salto a 17 (eco falso, pared del costado a 9 cm)
    a = avanzar(parametros(**VENIA))
    lecturas = [63] * 20 + [17, 17, 17, 63, 17, 121, 17, 17]
    for i, frente in enumerate(lecturas):
        a.paso(0.0, frente, 9, 40, 0.5, i * DT, DT)
    assert a.etapa != ESPERANDO and not a.freno_por_cerca


def test_pared_de_verdad_frena_aunque_pida_venir_acercandose():
    # a 0.26 m/s, como el robot real: medio segundo antes estaba a ~33 cm
    a = avanzar(parametros(velocidad=0.26, **VENIA))
    pista = Pista(pared_x=120.0)
    correr(a, pista)
    assert a.etapa == ESPERANDO and a.freno_por_cerca
    assert 14.0 <= pista.frente() <= 20.0


def test_recien_arranca_frente_a_una_pared_no_frena_por_cerca():
    # sin lecturas de medio segundo antes: queda el freno de siempre (distancia_parar)
    a = avanzar(parametros(**VENIA))
    for i, frente in enumerate([18, 18, 18, 18]):
        a.paso(0.0, frente, 13, 13, 0.0, i * DT, DT)
    assert not a.freno_por_cerca


def test_sin_el_freno_de_cerca_no_frena_a_20():
    a = avanzar(parametros(**VENIA))
    a.usar_freno_cerca = False
    pista = Pista(pared_x=120.0)
    correr(a, pista)
    assert not a.freno_por_cerca and pista.frente() <= 3.0 + 1
