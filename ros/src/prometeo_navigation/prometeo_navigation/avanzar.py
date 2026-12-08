# Avanzar por el pasillo entre un lugar y otro (parte 3 del mover nuevo, 2026-12-01).
#
# Solo logica, sin ROS: se prueba sin robot (test/test_avanzar.py). Como Giro y
# Acomodar: el nodo crea un Avanzar y le pasa lo que mide en cada vuelta; contesta
# la orden para las ruedas (avance m/s, giro rad/s) y deja eventos para el nodo.
#
# Lo que hace:
#   - Avanza a velocidad_avance y frena de a poco si se acerca a una pared (desde un
#     ancho de pasillo de distancia: proporcional a lo aprendido).
#   - Aprende el ancho del pasillo (AnchoAprendido): dos paredes, lecturas estables.
#   - Si el firmware NO esta centrando (le falta una pared o un costado mide mas que
#     pared_max_firmware_cm), centra el mover con los ultrasonidos (SeguidorDePared):
#     sigue la pared que queda, o el medio si las dos estan lejos. Con dos paredes
#     cerca no toca nada: centra el firmware y no se pisan.
#   - Con la IMU lista, centra con la IMU (08/12, centrar_con_imu) EN LUGAR del
#     seguidor de pared: rumbo deseado = el cardinal + unos grados hacia el medio del
#     pasillo (segun las paredes, con tope); gira en proporcion a lo que le falta para
#     mirar ahi. Endereza y se aleja de la pared a la vez. Si pide girar mas de 0,05
#     rad/s el firmware deja de centrar (centrado.c): con el robot derecho y al medio
#     pide poco y el firmware vuelve a hacer los ajustes finos.
#     ganancia_rumbo = 0 lo apaga. Sin IMU (perdida, calibrando): seguidor, como antes.
#   - Cuanto avanzo (Distancia): encoders, con el frente como testigo si hay pared
#     adelante; sin encoders, tiempo x velocidad. Avisa si no coinciden.
#   - Llega a distancia_parar sin que el detector aviso un lugar: frena y pide al
#     detector que mire alrededor (evento MIRAR_ALREDEDOR). Igual con parar_avance_cm
#     (08/12), mirando la mediana de las ultimas lecturas del frente: frena antes. Solo
#     si se venia acercando (parar_venia_s antes el frente marcaba hasta parar_venia_cm):
#     un eco falso que salta de 63 a 17 cm no frena. freno_por_cerca avisa al conductor
#     que freno por esto (si nadie avisa un lugar, sigue sin este freno: ver conductor).
#   - Atascado (Atascado): retrocede, se endereza y se recentra (un Acomodar sin
#     objetivo) y reintenta. Despues de max_intentos_atascado, avisa un CALLEJON:
#     ese camino no se puede recorrer.
#   - Sin ultrasonidos: frena y espera a que vuelvan (no avanza sin ver).
# Distancias en cm, velocidades en m/s, angulos en rad, tiempos en s.

import math
from collections import deque
from dataclasses import dataclass

from prometeo_navigation.acomodar import Acomodar, mediana
from prometeo_navigation.maniobras import ancho_pasillo

# Etapas
AVANZANDO = 'avanzando'
LIBERANDO = 'liberando'        # atascado: retrocede
ACOMODANDO = 'acomodando'      # atascado: se endereza y se recentra
ESPERANDO = 'esperando'        # freno: espera que el nodo le de otra orden
SIN_SENSORES = 'sin_sensores'

# Eventos para el nodo
MIRAR_ALREDEDOR = 'mirar_alrededor'
CALLEJON = 'callejon'


@dataclass
class ParametrosAvance:
    velocidad: float                # m/s por el pasillo
    velocidad_min: float            # m/s al frenar cerca de una pared
    distancia_parar_cm: float
    frenar_sin_ancho_cm: float      # desde donde frena si todavia no aprendio un ancho
    pared_max_firmware_cm: float    # TIENE QUE COINCIDIR con CENTRADO_PARED_MAX_MM del firmware
    ganancia_seguir: float          # rad/s por cm de error al seguir la pared
    ganancia_seguir_d: float        # rad/s por cm/s: frena la correccion si ya se esta acercando
    giro_max_seguir: float          # rad/s
    lecturas_ancho: int
    variacion_ancho_cm: float       # las ultimas lecturas no varian mas que esto: estable
    frente_testigo_max_cm: float    # el frente sirve de testigo si mide menos que esto
    tramo_testigo_cm: float         # se compara encoders contra frente cada tanto
    tolerancia_testigo: float       # fraccion: mas diferencia que esto = no coinciden
    ventana_atascado_s: float
    movimiento_minimo_cm: float     # menos que esto en la ventana = no se movio
    despegue_cm: float              # atascado: retrocede esto
    max_intentos_atascado: int
    costado_max_pasillo_cm: float = math.inf   # un costado mas lejos: no es pared del pasillo
    salto_ancho_cm: float = math.inf           # el ancho salta mas que esto: es un lugar
    frente_pegado_cm: float = 0.0              # venia a menos de esto y quedo sin eco: pegado
    segundos_pegado: float = 0.0               # ...y sigue sin eco al menos esto (0 = enseguida)
    encoders_seguro_cm: float = math.inf       # frente quieto y ruedas que suman esto: se movio
    max_contradicciones: int = 3               # ...salvo esto ventanas seguidas: ruedas patinando
    # Arranca a velocidad_min y llega a velocidad en esto (04/12: arrancaba muy fuerte). 0 = sin rampa
    rampa_s: float = 0.0
    # Testigo de los encoders (Distancia). 04/12: justo despues de un giro el frente salto
    # de 142 a 87 (dos ecos) y la posicion salto 55 cm: el mapeo creyo estar en otro lugar.
    lecturas_testigo: int = 1                  # el frente del testigo es la mediana de esto
    correccion_max_testigo_cm: float = math.inf  # una correccion mas grande es ruido: no corrige
    # Centrar con la IMU (08/12). 13:33 salio de un giro 10 grados torcido y nadie lo
    # corrigio; 15:32 (del 12 al 11) se torcio 26 grados y cruzo el pasillo de una pared
    # a la otra: el tope de 0,04 para no apagar el centrado del firmware la dejo sin fuerza.
    ganancia_rumbo: float = 0.0                # rad/s por grado que le falta. 0 = apagado
    giro_max_rumbo: float = 0.0                # rad/s: tope del giro
    centrado_grados_por_cm: float = 0.0        # grados hacia el medio por cm corrido
    centrado_max_grados: float = 0.0           # nunca apunta mas que esto fuera del cardinal
    centrado_zona_muerta_cm: float = 0.0       # corrido menos que esto: no apunta al medio
    # Frenar antes de la pared (08/12): el callejon se avisaba con el frente a 9-13 cm y el
    # robot (0,26 m/s reales) seguia 7-10 cm de largo: quedaba a 2-3 cm. Con 0.10 pedido no
    # se mueve, asi que no sirve ir mas lento: hay que frenar del todo, antes.
    parar_avance_cm: float = 0.0               # la mediana del frente a esto: frena. 0 = apagado
    lecturas_parar: int = 3                    # ...de tantas lecturas (una suelta no frena)
    # ...y solo si se venia acercando: parar_venia_s antes la mediana del frente era como
    # mucho parar_venia_cm. 08/12 16:35 y 16:38: al salir de la media vuelta del callejon el
    # frente salto de 63 a 17 (eco falso, con la pared del costado a 9 cm) y freno en bucle.
    parar_venia_cm: float = math.inf
    parar_venia_s: float = 0.0


class AnchoAprendido:
    """El ancho del pasillo: la mediana de las ultimas lecturas, solo si son estables.

    Solo se mide EN EL PASILLO: en un lugar (bifurcacion, curva) se usa el del pasillo
    anterior. Un lugar se nota porque un costado se abre: el ancho salta mas que
    salto_cm sobre el aprendido EN ESTE pasillo (el costado ve una pared lejana o no
    tiene eco), o un costado mide mas que costado_max_cm (sirve aunque en este pasillo
    todavia no haya aprendido nada).
    Al salir por una salida empieza un pasillo nuevo (nuevo_pasillo): ahi aprende su
    ancho, sea mas angosto o mas ancho. Mientras tanto valor sigue siendo el anterior.
    """

    def __init__(self, lecturas, variacion_max_cm, geo, costado_max_cm=math.inf,
                 salto_cm=math.inf):
        self._ventana = deque(maxlen=lecturas)
        self._variacion = variacion_max_cm
        self._geo = geo
        self._costado_max = costado_max_cm
        self._salto = salto_cm
        self.valor = None              # el ultimo aprendido (se conserva para siempre)
        self._del_pasillo = None       # el aprendido en el pasillo actual

    def nuevo_pasillo(self):
        """Salio por una salida: el pasillo nuevo puede tener otro ancho."""
        self._del_pasillo = None
        self._ventana.clear()

    def medir(self, izquierda, derecha):
        # Un costado mas lejos que costado_max no es la pared del pasillo: es una salida
        # que ve una pared lejana (en un cruce). Se trata igual que sin eco.
        if any(c is not None and c > self._costado_max for c in (izquierda, derecha)):
            izquierda = None
        ancho = ancho_pasillo(izquierda, derecha, self._geo)
        if (ancho is not None and self._del_pasillo is not None
                and ancho - self._del_pasillo > self._salto):
            ancho = None               # se abrio un costado: es un lugar, no el pasillo
        if ancho is None:
            self._ventana.clear()      # falta una pared: empieza de nuevo
            return
        self._ventana.append(ancho)
        if (len(self._ventana) == self._ventana.maxlen
                and max(self._ventana) - min(self._ventana) <= self._variacion):
            self.valor = self._del_pasillo = mediana(self._ventana)


def velocidad_de_avance(frente, ancho, p):
    """Cuanto avanzar: normal lejos, cada vez mas lento desde un ancho de pasillo de
    la pared de adelante, y 0 en distancia_parar. None (sin dato) = 0."""
    if frente is None or frente <= p.distancia_parar_cm:
        return 0.0
    frenar_desde = ancho if ancho is not None else p.frenar_sin_ancho_cm
    if frente >= frenar_desde:
        return p.velocidad
    fraccion = (frente - p.distancia_parar_cm) / (frenar_desde - p.distancia_parar_cm)
    return max(p.velocidad_min, p.velocidad * fraccion)


def corrido_cm(izquierda, derecha, objetivo_costado, p):
    """Cuanto le falta para estar donde tiene que estar (cm, + = ir a la izquierda).

    Dos paredes del pasillo: al medio. Una sola: a objetivo_costado de ella. Ninguna:
    None (no hay con que). Un costado a mas de costado_max_pasillo_cm no es pared de
    este pasillo (es una salida que ve una pared lejana): no se usa.
    """
    hay_izq, hay_der = (hay_pared(c) and c <= p.costado_max_pasillo_cm
                        for c in (izquierda, derecha))
    if hay_izq and hay_der:
        return (izquierda - derecha) / 2
    if hay_izq:
        return izquierda - objetivo_costado
    if hay_der:
        return -(derecha - objetivo_costado)
    return None


def rumbo_deseado(cardinal, izquierda, derecha, objetivo_costado, p):
    """El cardinal + unos grados hacia el medio (rad). Pegado a la izquierda: apunta
    un poco a la derecha, y al reves. Con tope y zona muerta (los costados saltan)."""
    corrido = corrido_cm(izquierda, derecha, objetivo_costado, p)
    if corrido is None or abs(corrido) < p.centrado_zona_muerta_cm:
        return cardinal
    grados = max(-p.centrado_max_grados,
                 min(p.centrado_max_grados, p.centrado_grados_por_cm * corrido))
    return cardinal + math.radians(grados)


def centrar_con_imu(rumbo_imu, cardinal, izquierda, derecha, objetivo_costado, p):
    """Giro (rad/s, + izquierda) para mirar al rumbo deseado, con la IMU.

    Proporcional: cuanto mas le falta, mas fuerte (10 grados con 0.02 -> 0.2 rad/s),
    con tope. Lo mide en cada paso: se adapta solo y llega a 0 al quedar bien.
    """
    deseado = rumbo_deseado(cardinal, izquierda, derecha, objetivo_costado, p)
    falta = math.degrees(math.atan2(math.sin(deseado - rumbo_imu),
                                    math.cos(deseado - rumbo_imu)))     # + = ir a la izquierda
    return max(-p.giro_max_rumbo, min(p.giro_max_rumbo, p.ganancia_rumbo * falta))


def usa_la_imu(rumbo_imu, p):
    """Centra con la IMU si esta lista (rumbo_imu no es None) y no esta apagado."""
    return rumbo_imu is not None and p.ganancia_rumbo > 0


def hay_pared(lectura):
    return lectura is not None and not math.isinf(lectura)


def firmware_centrando(izquierda, derecha, p):
    """El firmware solo centra con las dos paredes a menos de pared_max_firmware_cm."""
    return all(hay_pared(c) and c <= p.pared_max_firmware_cm for c in (izquierda, derecha))


class SeguidorDePared:
    """Centra con los ultrasonidos cuando el firmware no lo hace.

    Una pared: se mantiene a objetivo_costado de ella. Dos paredes lejos: al medio.
    Ninguna: no corrige (no hay con que). Un costado a mas de costado_max_pasillo_cm
    no es pared de este pasillo (es una pared lejana de un cruce, como en el ancho):
    no se sigue. Si no, al entrar a un cruce quiere ir "al medio" de dos paredes lejanas
    y ruidosas, zigzaguea y entra torcido. Proporcional + derivativo: la derivada
    (cuanto cambia el error por segundo) frena la correccion si ya se esta
    acercando, para no zigzaguear. Devuelve giro rad/s (+ izquierda).
    """

    def __init__(self, p):
        self.p = p
        self._anterior = None          # (lado, error, ahora)

    def olvidar(self):
        self._anterior = None

    def giro(self, izquierda, derecha, objetivo_costado, ahora):
        if firmware_centrando(izquierda, derecha, self.p):
            self._anterior = None
            return 0.0
        hay_izq, hay_der = (hay_pared(c) and c <= self.p.costado_max_pasillo_cm
                            for c in (izquierda, derecha))
        if hay_izq and hay_der:
            lado, error = 'medio', (izquierda - derecha) / 2      # + = esta corrido a la derecha
        elif hay_izq:
            lado, error = 'izq', izquierda - objetivo_costado     # + = lejos: ir a la izquierda
        elif hay_der:
            lado, error = 'der', -(derecha - objetivo_costado)    # lejos de la derecha: ir a la derecha
        else:
            self._anterior = None
            return 0.0
        derivada = 0.0
        if self._anterior is not None and self._anterior[0] == lado and ahora > self._anterior[2]:
            derivada = (error - self._anterior[1]) / (ahora - self._anterior[2])
        self._anterior = (lado, error, ahora)
        giro = self.p.ganancia_seguir * error + self.p.ganancia_seguir_d * derivada
        return max(-self.p.giro_max_seguir, min(self.p.giro_max_seguir, giro))


class Distancia:
    """Cuanto avanzo de verdad: encoders, con el frente como testigo.

    En cada paso devuelve los cm a sumar. Con pared adelante (a menos de
    frente_testigo_max_cm), cada tramo_testigo_cm compara lo que dijeron los
    encoders con lo que se acerco el frente; si no coinciden, corrige con el frente
    y deja un aviso. Sin encoders: lo mandado (tiempo x velocidad).
    Avisa solo cuando CAMBIA (dejan de llegar / vuelven), no en cada vuelta: si no,
    el panel se llena con 20 avisos iguales por segundo.
    """

    def __init__(self, p):
        self.p = p
        self.aviso = ''
        self._tramo = None             # (frente al empezar, encoders sumados)
        self._sin_encoders = False     # True = ya aviso que no llegan
        self._frentes = deque(maxlen=max(1, p.lecturas_testigo))

    def paso(self, encoders_cm, mandado_cm, frente):
        if encoders_cm is None:
            if not self._sin_encoders:
                self.aviso = 'sin encoders: distancia por tiempo x velocidad'
                self._sin_encoders = True
            self._tramo = None
            return mandado_cm
        if self._sin_encoders:
            self.aviso = 'volvieron los encoders'
            self._sin_encoders = False
        if not hay_pared(frente) or frente > self.p.frente_testigo_max_cm:
            self._tramo = None
            self._frentes.clear()
            return encoders_cm
        # La mediana de las ultimas lecturas: un eco suelto no mueve el testigo. Recien
        # empieza a comparar con la ventana llena (tambien despues de un giro: cada
        # Avanzar arranca con una Distancia nueva)
        self._frentes.append(frente)
        if len(self._frentes) < self._frentes.maxlen:
            return encoders_cm
        frente = mediana(self._frentes)
        if self._tramo is None:
            self._tramo = (frente, 0.0)
            return encoders_cm
        frente_inicio, sumado = self._tramo
        sumado += encoders_cm
        acercado = frente_inicio - frente
        if max(sumado, acercado) < self.p.tramo_testigo_cm:
            self._tramo = (frente_inicio, sumado)
            return encoders_cm
        self._tramo = (frente, 0.0)
        if abs(sumado - acercado) > self.p.tolerancia_testigo * max(abs(sumado), abs(acercado)):
            if abs(acercado - sumado) > self.p.correccion_max_testigo_cm:
                self.aviso = 'frente dudoso: %.0f cm contra %.0f de los encoders, no corrijo' % (
                    acercado, sumado)
                return encoders_cm
            self.aviso = 'encoders desconfiables: %.0f cm contra %.0f del frente' % (
                sumado, acercado)
            return encoders_cm + (acercado - sumado)     # corrige el tramo con el frente
        return encoders_cm


class Atascado:
    """Manda avanzar y no avanza. El frente es el testigo: si baja, se mueve (aunque
    los encoders digan 0: estan fallando). Sin pared adelante solo quedan los encoders.

    No decide (empieza la ventana de nuevo) si no lo puede saber:
    - frenado: la placa freno los motores (sin ordenes por la red, freno de pared).
      No avanza porque lo frenaron, no porque este trabado.
    - Sin pared adelante y en la ventana faltaron los encoders (no llegaron por la red):
      lo que sumaron es menos de lo que avanzo.

    Frente clavado (robot real 03/12: se quedaba en 30 o 61 cm mientras las ruedas
    sumaban 36-49 cm, y daba atascado falso): si los encoders suman encoders_seguro_cm
    o mas, se movio aunque el frente no baje. Pero si esa contradiccion se repite
    max_contradicciones ventanas seguidas, le cree al frente: pueden ser ruedas
    patinando contra algo.
    """

    def __init__(self, p):
        self.p = p
        self._desde = None             # (ahora, frente, encoders acumulados)
        self._encoders = 0.0
        self._faltaron = False         # en esta ventana hubo vueltas sin encoders
        self._contradicciones = 0      # ventanas seguidas: el frente quieto y las ruedas mucho

    def reiniciar(self):
        self._desde = None
        self._encoders = 0.0
        self._faltaron = False
        self._contradicciones = 0

    def paso(self, mandando_avanzar, encoders_cm, frente, ahora, frenado=False):
        """True si esta atascado (en la ultima ventana_atascado_s no avanzo)."""
        if not mandando_avanzar or frenado:
            self.reiniciar()
            return False
        if encoders_cm is None:
            self._faltaron = True
        self._encoders += encoders_cm or 0.0
        if self._desde is None:
            self._desde = (ahora, frente, self._encoders)
            return False
        inicio, frente_inicio, encoders_inicio = self._desde
        if ahora - inicio < self.p.ventana_atascado_s:
            return False
        minimo = self.p.movimiento_minimo_cm
        if hay_pared(frente) and hay_pared(frente_inicio):
            se_movio = frente_inicio - frente >= minimo
            if se_movio:
                self._contradicciones = 0
            elif self._encoders - encoders_inicio >= self.p.encoders_seguro_cm:
                self._contradicciones += 1      # frente clavado: le cree a las ruedas...
                se_movio = self._contradicciones < self.p.max_contradicciones   # ...un rato
        else:
            se_movio = self._faltaron or self._encoders - encoders_inicio >= minimo
        self._desde = (ahora, frente, self._encoders)
        self._faltaron = False
        return not se_movio


class Avanzar:
    """Avanza hasta que el nodo le de otra orden. Se usa llamando a paso().

    eventos: lista que el nodo vacia (MIRAR_ALREDEDOR, CALLEJON).
    avisos: textos para el panel (el nodo los publica y vacia).
    """

    def __init__(self, p, geo, parametros_acomodo, parametros_giro, ancho, cardinal,
                 objetivo_costado, ahora, ve_si_se_mueve=True):
        self.p = p
        self.geo = geo
        self.pa = parametros_acomodo
        self.pg = parametros_giro
        self.ancho = ancho                         # un AnchoAprendido (compartido con el mover)
        self.cardinal = cardinal
        self.objetivo_costado = objetivo_costado   # a que distancia seguir una sola pared
        self.ve_si_se_mueve = ve_si_se_mueve
        self.seguidor = SeguidorDePared(p)
        self.distancia = Distancia(p)
        self.atascado = Atascado(p)
        self.etapa = AVANZANDO
        self.intentos = 0
        self.eventos = []
        self.avisos = []
        self.avanzado_cm = 0.0                     # lo que suma a la libreta (nodo)
        self._orden = (0.0, 0.0)
        self._acomodo = None
        self._con_encoders = False
        self._frenado = False
        self._ultimo_frente = None                 # la ultima lectura del frente con numero
        self._sin_eco_desde = None                 # hora de la primera lectura sin eco seguida
        self._avanzado_al_liberar = 0.0            # avanzado_cm al terminar la ultima liberacion
        self._etapa_antes_sin_sensores = AVANZANDO  # a que etapa vuelve al volver los sensores
        self._rampa_desde = None                   # hora en que arranco (None = esta parado)
        self._rumbo_imu = None                     # el angulo de la IMU de este paso (o None)
        self._frentes = deque(maxlen=max(1, p.lecturas_parar))   # para parar_avance_cm
        self._historia_frente = deque(maxlen=60)   # (hora, frente): se venia acercando?
        self.usar_freno_cerca = True               # el conductor lo apaga si freno de mas
        self.freno_por_cerca = False               # freno por parar_avance_cm (no por un lugar)

    def paso(self, angulo, frente, izquierda, derecha, encoders_cm, ahora, dt, frenado=False,
             rumbo_imu=None):
        """(avance m/s, giro rad/s). encoders_cm: lo que midieron desde el paso
        anterior (None si no llegan). dt: segundos desde el paso anterior.
        frenado: la placa dice que freno los motores (el atascado no cuenta).
        rumbo_imu: el angulo SOLO si viene de la IMU lista (rad); None si no: sin
        IMU no se corrige el rumbo (los encoders patinan)."""
        self._frenado = frenado
        self._rumbo_imu = rumbo_imu
        mandado_cm = self._orden[0] * dt * 100
        self._con_encoders = encoders_cm is not None
        delta = self.distancia.paso(encoders_cm, mandado_cm, frente)
        self.avanzado_cm += delta
        if self.distancia.aviso:
            self.avisos.append(self.distancia.aviso)
            self.distancia.aviso = ''
        self._orden = self._decidir(angulo, frente, izquierda, derecha, encoders_cm, ahora)
        return self._orden

    def _decidir(self, angulo, frente, izquierda, derecha, encoders_cm, ahora):
        if self.etapa == ESPERANDO:
            return 0.0, 0.0
        if frente is None and izquierda is None and derecha is None:
            if self.etapa != SIN_SENSORES:
                self.avisos.append('sin ultrasonidos: freno y espero')
                self._etapa_antes_sin_sensores = self.etapa   # se acuerda que estaba haciendo
            self.etapa = SIN_SENSORES
            return 0.0, 0.0
        if self.etapa == SIN_SENSORES:
            self.etapa = self._etapa_antes_sin_sensores       # sigue con lo que estaba
            self.avisos.append('volvieron los ultrasonidos: sigo %s' % self.etapa)
            if self.etapa == ACOMODANDO:
                self._acomodo = None    # el acomodo cuenta tiempos: lo empieza de nuevo
            self.atascado.reiniciar()
        if self.etapa == LIBERANDO:
            return self._liberando()
        if self.etapa == ACOMODANDO:
            return self._acomodando(angulo, frente, izquierda, derecha, ahora)
        return self._avanzando(frente, izquierda, derecha, encoders_cm, ahora)

    def _avanzando(self, frente, izquierda, derecha, encoders_cm, ahora):
        self.ancho.medir(izquierda, derecha)
        if self._pegado(frente, ahora):
            return self._empezar_a_liberarse(
                'frente sin eco pegado a la pared (venia a %.0f cm): retrocedo' % self._ultimo_frente)
        if hay_pared(frente) and frente <= self.p.distancia_parar_cm:
            self.etapa = ESPERANDO
            self.eventos.append(MIRAR_ALREDEDOR)
            self.avisos.append('llegue a una pared sin aviso de lugar: pido mirar alrededor')
            return 0.0, 0.0
        if self._pared_cerca(frente, ahora):
            self.freno_por_cerca = True
            self.etapa = ESPERANDO
            self.eventos.append(MIRAR_ALREDEDOR)
            self.avisos.append('pared adelante a %.0f cm sin aviso de lugar: freno y pido '
                               'mirar alrededor' % mediana(list(self._frentes)))
            return 0.0, 0.0
        avance = self._con_rampa(velocidad_de_avance(frente, self.ancho.valor, self.p), ahora)
        if self.ve_si_se_mueve and self.atascado.paso(avance > 0, encoders_cm, frente, ahora,
                                                      self._frenado):
            return self._empezar_a_liberarse()
        if self.intentos and self.avanzado_cm - self._avanzado_al_liberar > 2 * self.p.despegue_cm:
            self.intentos = 0                      # ya paso por donde se trababa
        if usa_la_imu(self._rumbo_imu, self.p):
            self.seguidor.olvidar()                # al volver al seguidor, sin derivada vieja
            return avance, centrar_con_imu(self._rumbo_imu, self.cardinal, izquierda,
                                           derecha, self.objetivo_costado, self.p)
        giro = self.seguidor.giro(izquierda, derecha, self.objetivo_costado, ahora)
        return avance, giro

    def _pared_cerca(self, frente, ahora):
        """True si la mediana de las ultimas lecturas_parar del frente llego a
        parar_avance_cm y se venia acercando (ver _venia_acercandose). Sin dato no
        cuenta; sin eco (inf) es "lejos"."""
        if self.p.parar_avance_cm <= 0 or not self.usar_freno_cerca or frente is None:
            return False
        self._frentes.append(frente)
        self._historia_frente.append((ahora, frente))
        if len(self._frentes) < self._frentes.maxlen:
            return False
        cerca = mediana(list(self._frentes))
        return (hay_pared(cerca) and cerca <= self.p.parar_avance_cm
                and self._venia_acercandose(ahora))

    def _venia_acercandose(self, ahora):
        """True si parar_venia_s antes (+-0,2 s) la mediana del frente era como mucho
        parar_venia_cm. Una pared de verdad se acerca de a poco (a 0,26 m/s, medio
        segundo antes estaba ~13 cm mas lejos); un eco falso salta de golpe. Si todavia
        no hay lecturas de esa hora (recien arranca), no frena: queda el freno de siempre
        (distancia_parar_cm) y el callejon del detector."""
        if self.p.parar_venia_s <= 0:
            return True
        antes = [f for t, f in self._historia_frente
                 if abs(ahora - self.p.parar_venia_s - t) <= 0.2]
        if not antes:
            return False
        venia = mediana(antes)
        return hay_pared(venia) and venia <= self.p.parar_venia_cm

    def _con_rampa(self, avance, ahora):
        """Arranque suave: sale a velocidad_min y sube parejo hasta velocidad en rampa_s.
        Cada vez que queda en 0 (freno, pared) la rampa empieza de nuevo."""
        if avance <= 0 or self.p.rampa_s <= 0:
            self._rampa_desde = None
            return avance
        if self._rampa_desde is None:
            self._rampa_desde = ahora
        fraccion = min(1.0, (ahora - self._rampa_desde) / self.p.rampa_s)
        tope = self.p.velocidad_min + (self.p.velocidad - self.p.velocidad_min) * fraccion
        return min(avance, tope)

    def _pegado(self, frente, ahora):
        """True si quedo tan cerca de la pared que el ultrasonido no la mide.

        Pegado a la pared (menos de ~1 cm en Gazebo, ~2 cm el HC-SR04) no vuelve eco y
        llega 400, lo mismo que "no hay nada". Avanzando, el frente no puede pasar de
        cerca a libre de golpe: si venia a menos de frente_pegado_cm y queda sin eco,
        esta pegado. Si no se ve, el mover sigue empujando la pared, y como las ruedas
        patinan, los encoders dicen que se mueve y el atascado no lo nota.
        El HC-SR04 real a veces pierde un eco con la pared a la vista: tiene que seguir
        sin eco segundos_pegado (varias lecturas), no una sola.
        """
        if frente is None:
            return False
        if math.isfinite(frente):
            self._ultimo_frente = frente
            self._sin_eco_desde = None
            return False
        if self._ultimo_frente is None or self._ultimo_frente > self.p.frente_pegado_cm:
            return False
        if self._sin_eco_desde is None:
            self._sin_eco_desde = ahora
        return ahora - self._sin_eco_desde >= self.p.segundos_pegado

    def _empezar_a_liberarse(self, aviso=None):
        self.intentos += 1
        if self.intentos > self.p.max_intentos_atascado:
            self.etapa = ESPERANDO
            self.eventos.append(CALLEJON)
            self.avisos.append('atascado sin remedio: lo trato como callejon')
            return 0.0, 0.0
        self.avisos.append((aviso or 'atascado: retrocedo y reintento') + ' (%d)' % self.intentos)
        self._ultimo_frente = None
        self._sin_eco_desde = None
        self.etapa = LIBERANDO
        self._liberar_desde = self.avanzado_cm
        self.atascado.reiniciar()
        return 0.0, 0.0

    def _liberando(self):
        if self._liberar_desde - self.avanzado_cm >= self.p.despegue_cm:
            self.etapa = ACOMODANDO
            self._acomodo = None
            return 0.0, 0.0
        return -self.p.velocidad_min, 0.0

    def _acomodando(self, angulo, frente, izquierda, derecha, ahora):
        if self._acomodo is None:   # sin objetivo: solo se endereza, verifica y se recentra
            self._acomodo = Acomodar(self.pa, self.geo, self.pg, self.cardinal, ahora,
                                     ve_si_se_mueve=self.ve_si_se_mueve,
                                     con_encoders=self._con_encoders)
            self._acomodo_cm = self.avanzado_cm
        orden = self._acomodo.paso(angulo, frente, izquierda, derecha,
                                   self.avanzado_cm - self._acomodo_cm, ahora)
        if not self._acomodo.termino():
            return orden
        if self._acomodo.aviso:
            self.avisos.append(self._acomodo.aviso)
        self.etapa = AVANZANDO
        self._avanzado_al_liberar = self.avanzado_cm
        self.atascado.reiniciar()
        return 0.0, 0.0
