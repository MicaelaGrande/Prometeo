# Acomodarse en el punto de giro (parte 2 del mover nuevo, 2026-12-01).
#
# Solo logica, sin ROS: se prueba sin robot (test/test_acomodar.py). Antes de girar,
# el robot pone su CENTRO donde puede girar sin rozar y queda en el medio del
# pasillo nuevo. Como Giro: el nodo crea un Acomodar y le pasa lo que mide en cada
# vuelta; contesta la orden para las ruedas (avance m/s, giro rad/s).
#
# REGLA (Micaela, 01/12): no suponer que la trayectoria salio bien. En cada paso se
# VERIFICA con los sensores donde quedo de verdad.
#
# Etapas:
#   0. ESPERANDO_QUIETO (con espera_quieto_max_s): llega rodando del pasillo; frena y
#      espera a que los encoders dejen de sumar antes de hacer nada (04/12).
#   1. ENDEREZANDO: si llego torcido, se endereza al cardinal con la IMU (un Giro con
#      giro 0). Asi avanza/retrocede paralelo a las paredes y no se va contra un costado.
#   2. A lo largo del pasillo, una de dos:
#      - YENDO: hay eco adelante -> hasta que el frente (mediana de varias lecturas,
#        por el ruido) mida el objetivo. Esquina/callejon: frente_para_girar(ancho);
#        puerta con F0/F1: frente_en_el_medio_de_la_puerta.
#        Con frenado_cm (04/12): no va "hasta que mida el objetivo" (se pasaba e iba y
#        volvia): corta cuando falta lo que sigue de largo, MIRANDO mide ya quieto, y si
#        hace falta da otro paso mas corto. Y no avanza si lo que sigue de largo lo deja
#        a distancia_parar del frente.
#      - Puerta SIN eco adelante (encoders + ultrasonido del costado):
#        BUSCANDO_BORDE: retrocede hasta que el costado de la puerta se abre: el sensor
#          esta en el borde de adelante de la puerta (una marca de la pista, segura).
#        TRAMO: retrocede lo que falta para el medio (ancho/2 - costado_adelante) con
#          los encoders, chequeando que la puerta siga abierta. Si se cierra antes, el
#          sensor llego al otro borde: ya sabe el ancho real de la puerta.
#        AJUSTE: avanza lo justo para quedar en el medio con ese ancho real.
#        Sin ancho aprendido hace eso de entrada (de borde a borde).
#      Mientras se mueve vigila los costados: si uno mide menos que costado_minimo,
#      frena (va despacio, el centrado del firmware esta apagado).
#   3. VERIFICANDO: para girar en el lugar, el centro tiene que estar a mas que el
#      radio de giro (+ margen) de CADA pared. Si un costado esta muy cerca:
#   4. RECENTRANDO (no se puede mover de costado): gira angulo_recentrar HACIA EL LADO
#      LIBRE, avanza, se endereza, y vuelve a acomodarse. Si adelante no hay lugar para
#      eso, primero retrocede derecho. 08/12: antes giraba hacia la pared cercana y
#      retrocedia (como estacionar): la trompa iba contra la pared roja (esquina 8: la
#      derecha a 7 cm, giro a la derecha y el frente quedo a 4 cm).
#   5. TERMINADO. Si algo no sale (tiempo, intentos), acepta donde quedo y deja un
#      aviso para el panel: girar unos cm corrido no es grave, y el giro tiene su
#      propia escalera. Aca nunca hay BLOQUEADA.
# La velocidad minima a la que se mueve se APRENDE: arranca baja y, si manda moverse
# y no se mueve (sin pared cerca), la sube de a poco hasta velocidad_max.
# TRABADO: para ATRAS (no hay sensor atras: puede estar contra una pared), si en
# sin_moverse_s el frente no cambia, deja de empujar enseguida, sin subir la velocidad
# (empujar una pared mas fuerte recalienta los motores). Para adelante, si ya va a
# velocidad_max y sigue sin moverse. Despues verifica desde donde quedo, con aviso.
# Testigos de que se mueve: el frente (si tiene eco) y los encoders (si llegan). Sin
# encoders avanzado_cm es tiempo x velocidad: siempre "avanza", asi que no sirve.
# Distancias en cm, velocidades en m/s, angulos en rad, tiempos en s.

import math
from collections import deque
from dataclasses import dataclass

from prometeo_navigation.giro import Giro
from prometeo_navigation.maniobras import (
    frente_en_el_medio_de_la_puerta, frente_para_girar, normalizar_angulo)

# Etapas
ENDEREZANDO = 'enderezando'
YENDO = 'yendo'
MIRANDO = 'mirando'
BUSCANDO_BORDE = 'buscando_borde'
TRAMO = 'tramo'
AJUSTE = 'ajuste'
VERIFICANDO = 'verificando'
ESPERANDO_QUIETO = 'esperando_quieto'   # llega rodando del pasillo: primero que pare
RECENTRANDO = 'recentrando'
# fases de RECENTRANDO
ATRAS = 'atras'               # retrocede derecho para hacer lugar adelante
ADELANTE = 'adelante'         # avanza inclinado hacia el lado libre
MARGEN_RECENTRAR_CM = 3.0     # lugar extra adelante para la maniobra
TERMINADO = 'terminado'

# Lado de la puerta
IZQUIERDA = 'izquierda'
DERECHA = 'derecha'

QUIETO_CM = 0.5          # los encoders suman menos que esto en espera_quieto_s: esta quieto
PASO_MINIMO_CM = 1.0     # con frenado_cm, el paso mas corto: arranca y corta enseguida


@dataclass
class ParametrosAcomodo:
    """Los valores de partida.yaml (y de robot.yaml), ya en las unidades de aca."""
    tolerancia_cm: float          # a lo largo del pasillo, +- esto alcanza
    velocidad_max: float          # m/s
    velocidad_min_inicial: float  # m/s, provisoria: se aprende
    paso_velocidad: float         # m/s que sube si no se mueve
    ganancia: float               # m/s por cm que falta
    lecturas_mediana: int
    espera_quieto_s: float
    sin_moverse_s: float          # manda moverse y no cambia nada en este tiempo
    tiempo_max_s: float           # despues acepta donde quedo y avisa
    distancia_parar_cm: float     # el frente nunca mas cerca que esto
    costado_minimo_cm: float      # un costado mas cerca que esto: frena
    radio_giro_cm: float          # del centro a la esquina mas lejana del robot (robot.yaml)
    margen_giro_cm: float
    angulo_recentrar: float       # rad
    max_recentrados: int
    umbral_abierto_sin_ancho_cm: float   # costado "abierto" si no hay ancho aprendido
    # Robot real 04/12: despues de mandar 0 sigue de largo 8-11 cm, y llegaba al punto de
    # giro todavia rodando. Con 0 se comporta como antes (lo usan las pruebas viejas).
    frenado_cm: float = 0.0          # lo que sigue de largo: YENDO corta antes por esto
    espera_quieto_max_s: float = 0.0  # al empezar y al MIRAR espera quieto hasta esto


# --- Cuentas ----------------------------------------------------------------------

def frente_minimo_para_girar(p, geo):
    """El frente mas cerca que esto no deja girar sin chocar la pared de adelante."""
    return p.radio_giro_cm + p.margen_giro_cm - geo.frente_adelante


def costado_necesario(p, geo):
    """Lo minimo que tiene que medir un costado para girar sin rozar esa pared."""
    return p.radio_giro_cm + p.margen_giro_cm - geo.costado_al_costado


def objetivo_esquina(ancho, p, geo):
    """Frente objetivo con pared adelante: el medio del pasillo nuevo, pero nunca
    mas cerca de lo que deja girar. Sin ancho aprendido: lo minimo para girar."""
    minimo = frente_minimo_para_girar(p, geo)
    if ancho is None:
        return minimo
    return max(frente_para_girar(ancho, geo), minimo)


def objetivo_puerta(frente_inicial, frente_final, geo):
    """Frente objetivo en una puerta con eco adelante, o None si no hay F0/F1."""
    return frente_en_el_medio_de_la_puerta(frente_inicial, frente_final, geo)


def tramo_desde_el_borde(ancho, geo):
    """Cuanto retroceder desde que el sensor ve el borde de adelante de la puerta
    hasta que el CENTRO queda en el medio (suponiendo que la puerta mide 'ancho').
    Puede dar negativo (puerta angosta): entonces hay que avanzar."""
    return ancho / 2 - geo.costado_adelante


def avance_desde_el_otro_borde(ancho_real, geo):
    """El sensor llego al borde de atras de la puerta (midio el ancho real): cuanto
    avanzar para que el CENTRO quede en el medio."""
    return ancho_real / 2 + geo.costado_adelante


def corrimiento_necesario(izquierda, derecha, p, geo, abierto_cm=math.inf):
    """Cuanto correrse de costado (cm, + izquierda) para tener lugar para girar.

    Con dos paredes: al medio. Con una: lo justo para alejarse. 0 si ya hay lugar.
    inf / None = no hay pared de ese lado. Un costado a mas de abierto_cm tampoco es
    pared: es la salida del lugar (08/12 16:39, curva 9: la salida a 79 cm contaba
    como pared, "al medio" daba 36 cm y retrocedio inclinado 72 cm).
    """
    necesario = costado_necesario(p, geo)
    hay_izq = izquierda is not None and not math.isinf(izquierda) and izquierda <= abierto_cm
    hay_der = derecha is not None and not math.isinf(derecha) and derecha <= abierto_cm
    falta_izq = hay_izq and izquierda < necesario
    falta_der = hay_der and derecha < necesario
    if not falta_izq and not falta_der:
        return 0.0
    if hay_izq and hay_der:
        return (izquierda - derecha) / 2      # al medio del pasillo
    if falta_izq:
        return -(necesario - izquierda)       # alejarse de la izquierda: a la derecha
    return necesario - derecha                # alejarse de la derecha: a la izquierda


def maniobra_para_correrse(corrimiento, angulo):
    """(giro rad, avance cm) para correrse de costado avanzando inclinado.

    Gira HACIA el lado al que se quiere correr (el lado libre, lejos de la pared
    cercana) y avanza: se corre sin(angulo) cm por cada cm que avanza. + = izquierda.
    """
    giro = math.copysign(angulo, corrimiento)
    return giro, abs(corrimiento) / math.sin(angulo)


def retroceso_antes_de_recentrar(frente, avance_cm, angulo, distancia_parar_cm):
    """Cuanto retroceder derecho ANTES de la maniobra, para que avanzar avance_cm
    inclinado no lo deje a menos de distancia_parar_cm (+ MARGEN_RECENTRAR_CM) del
    frente. Sin eco adelante (inf) o sin dato (None, no se sabe: no retrocede a ciegas
    mas de lo que va a avanzar): como mucho avance_cm."""
    if frente is None:
        return avance_cm * math.cos(angulo)
    falta = avance_cm * math.cos(angulo) + distancia_parar_cm + MARGEN_RECENTRAR_CM - frente
    return max(0.0, min(falta, avance_cm))


def mediana(valores):
    ordenados = sorted(valores)
    n = len(ordenados)
    if n == 0:
        return None
    medio = n // 2
    return ordenados[medio] if n % 2 else (ordenados[medio - 1] + ordenados[medio]) / 2


# --- La clase ------------------------------------------------------------------------

class Acomodar:
    """Lleva el centro del robot al punto de giro. Se usa llamando a paso().

    Con objetivo_frente: va hasta que el frente mida eso (hay eco adelante).
    Sin objetivo_frente y con lado_puerta: usa la marca del costado de la puerta.
    Sin ninguno de los dos (ADELANTE): solo se endereza y verifica el lugar.
    cardinal: hacia donde enderezarse (rad). parametros_giro: para los Giro de
    enderezarse y recentrarse.
    """

    def __init__(self, p, geo, parametros_giro, cardinal, ahora, objetivo_frente=None,
                 lado_puerta=None, ancho=None, ve_si_se_mueve=True, con_encoders=True):
        self.p = p
        self.geo = geo
        self.pg = parametros_giro
        self.cardinal = cardinal
        self.objetivo_frente = objetivo_frente
        self.lado_puerta = lado_puerta
        self.ancho = ancho
        self.ve_si_se_mueve = ve_si_se_mueve
        self.con_encoders = con_encoders   # False: avanzado_cm es tiempo x velocidad
        self.inicio = ahora
        self.velocidad_min = p.velocidad_min_inicial
        self.recentrados = 0
        self.aviso = ''
        self._frentes = deque(maxlen=p.lecturas_mediana)
        self._giro = None
        self._despues_del_giro = None
        self._yendo_falta = None     # cuanto faltaba al empezar este tramo de YENDO (cm)
        self._quieto_ref = None      # (avanzado_cm, hora) desde que los encoders no cambian
        self._fase = None            # RECENTRANDO: ATRAS o ADELANTE
        self._avanzado_recentrar = 0.0
        if p.espera_quieto_max_s > 0:
            self._pasar(ESPERANDO_QUIETO, 0.0, ahora)
        else:
            self._empezar_enderezar(ahora)

    def termino(self):
        return self.etapa == TERMINADO

    # --- lo que usa el nodo -----------------------------------------------------

    def paso(self, angulo, frente, izquierda, derecha, avanzado_cm, ahora):
        """(avance m/s, giro rad/s). frente/izquierda/derecha en cm (inf sin eco,
        None si fallo el sensor); avanzado_cm desde que empezo (negativo = atras)."""
        if self.termino():
            return 0.0, 0.0
        if frente is not None:
            self._frentes.append(frente)
        if ahora - self.inicio > self.p.tiempo_max_s:
            return self._terminar('se acabo el tiempo de acomodarse: giro donde quede')
        if self._giro is not None:
            return self._girando(angulo, avanzado_cm, ahora)
        etapa = {ESPERANDO_QUIETO: self._esperando_quieto, YENDO: self._yendo, MIRANDO: self._mirando,
                 BUSCANDO_BORDE: self._buscando_borde, TRAMO: self._tramo,
                 AJUSTE: self._ajuste, VERIFICANDO: self._verificando,
                 RECENTRANDO: self._recentrando}[self.etapa]
        return etapa(frente, izquierda, derecha, avanzado_cm, ahora)

    # --- etapas ---------------------------------------------------------------------

    def _esperando_quieto(self, frente, izquierda, derecha, avanzado_cm, ahora):
        """Llega rodando del pasillo (robot real 04/12: empezaba a enderezarse con las
        ruedas a ~80 rpm y se pegaba a la pared de adelante). Frena y espera a parar."""
        if self._quieto(avanzado_cm, ahora):
            self._frentes.clear()                 # las lecturas de mientras rodaba no sirven
            self._empezar_enderezar(ahora)
        return 0.0, 0.0

    def _quieto(self, avanzado_cm, ahora):
        """True cuando los encoders no suman en espera_quieto_s (o pasaron
        espera_quieto_max_s desde que empezo la etapa: no espera para siempre)."""
        if self._quieto_ref is None or abs(avanzado_cm - self._quieto_ref[0]) > QUIETO_CM:
            self._quieto_ref = (avanzado_cm, ahora)
        return (ahora - self._quieto_ref[1] >= self.p.espera_quieto_s
                or ahora - self._desde >= self.p.espera_quieto_max_s)

    def _empezar_enderezar(self, ahora):
        self._girar_a(self.cardinal, ahora, despues=self._empezar_a_lo_largo, etapa=ENDEREZANDO)

    def _empezar_a_lo_largo(self, avanzado_cm, ahora):
        if self.objetivo_frente is not None:
            self._pasar(YENDO, avanzado_cm, ahora)
        elif self.lado_puerta is not None:
            self._pasar(BUSCANDO_BORDE, avanzado_cm, ahora)
        else:
            self._pasar(VERIFICANDO, avanzado_cm, ahora)

    def _yendo(self, frente, izquierda, derecha, avanzado_cm, ahora):
        actual = mediana(self._frentes)
        if actual is None:
            return 0.0, 0.0
        error = actual - self.objetivo_frente        # + = falta avanzar
        if self._alcanza(actual):
            self._frentes.clear()
            return self._pasar(MIRANDO, avanzado_cm, ahora)
        if self._muy_cerca_de_un_costado(izquierda, derecha):
            return self._pasar(VERIFICANDO, avanzado_cm, ahora)
        if error > 0 and actual <= self.p.distancia_parar_cm:
            return self._pasar(VERIFICANDO, avanzado_cm, ahora)   # no se acerca mas
        if self.p.frenado_cm > 0:
            if self._yendo_falta is None:
                self._yendo_falta = abs(error)
            # Red de seguridad: con el frente crudo (la mediana llega tarde), si lo que
            # sigue de largo lo deja a distancia_parar o menos, no se acerca mas.
            if (error > 0 and frente is not None and math.isfinite(frente)
                    and frente - self.p.frenado_cm <= self.p.distancia_parar_cm):
                return self._pasar(VERIFICANDO, avanzado_cm, ahora)
            # Frenar antes: corta cuando lo que falta es lo que sigue de largo. MIRANDO
            # espera quieto, vuelve a medir y, si hace falta, da otro paso mas corto.
            movido = abs(avanzado_cm - self._desde_cm)
            if movido >= max(self._yendo_falta - self.p.frenado_cm, PASO_MINIMO_CM):
                return self._pasar(MIRANDO, avanzado_cm, ahora)
        if self._aprender_velocidad(actual, avanzado_cm, ahora, atras=error < 0):
            return self._trabado(avanzado_cm, ahora)
        velocidad = min(max(self.p.ganancia * abs(error), self.velocidad_min),
                        self.p.velocidad_max)
        return math.copysign(velocidad, error), 0.0

    def _mirando(self, frente, izquierda, derecha, avanzado_cm, ahora):
        if self.p.espera_quieto_max_s > 0:
            # Mide recien con el robot quieto: lo que leyo mientras seguia de largo no vale
            if not self._quieto(avanzado_cm, ahora):
                self._frentes.clear()
                return 0.0, 0.0
        elif ahora - self._desde < self.p.espera_quieto_s:
            return 0.0, 0.0
        if len(self._frentes) < self.p.lecturas_mediana:
            return 0.0, 0.0
        if self._alcanza(mediana(self._frentes)):
            return self._pasar(VERIFICANDO, avanzado_cm, ahora)
        return self._pasar(YENDO, avanzado_cm, ahora)

    def _alcanza(self, frente):
        """El frente esta a tolerancia del objetivo y, aunque la tolerancia sea grande,
        deja girar sin tocar la pared de adelante (04/12: con tolerancia chica, como cada
        paso mueve ~10 cm, iba y volvia; quedar unos cm corrido del medio no molesta: el
        pasillo lo centra despues)."""
        minimo = min(frente_minimo_para_girar(self.p, self.geo), self.objetivo_frente)
        return (abs(frente - self.objetivo_frente) <= self.p.tolerancia_cm
                and frente >= minimo)

    def _buscando_borde(self, frente, izquierda, derecha, avanzado_cm, ahora):
        if self._puerta_abierta(izquierda, derecha):
            self._borde_cm = avanzado_cm             # el sensor esta en el borde de adelante
            return self._pasar(TRAMO, avanzado_cm, ahora)
        if self._muy_cerca_de_un_costado(izquierda, derecha):
            return self._pasar(VERIFICANDO, avanzado_cm, ahora)
        if self._aprender_velocidad(frente, avanzado_cm, ahora, atras=True):
            return self._trabado(avanzado_cm, ahora)
        return -self.velocidad_min, 0.0

    def _tramo(self, frente, izquierda, derecha, avanzado_cm, ahora):
        retrocedido = self._borde_cm - avanzado_cm
        if not self._puerta_abierta(izquierda, derecha):
            # Se cerro: el sensor llego al otro borde. Ya sabe el ancho real.
            self._ajuste_cm = avance_desde_el_otro_borde(retrocedido, self.geo)
            return self._pasar(AJUSTE, avanzado_cm, ahora)
        if self.ancho is not None and retrocedido >= tramo_desde_el_borde(self.ancho, self.geo):
            return self._pasar(VERIFICANDO, avanzado_cm, ahora)
        if self._muy_cerca_de_un_costado(izquierda, derecha):
            return self._pasar(VERIFICANDO, avanzado_cm, ahora)
        if self._aprender_velocidad(frente, avanzado_cm, ahora, atras=True):
            return self._trabado(avanzado_cm, ahora)
        return -self.velocidad_min, 0.0

    def _ajuste(self, frente, izquierda, derecha, avanzado_cm, ahora):
        falta = self._ajuste_cm - (avanzado_cm - self._desde_cm)
        if abs(falta) <= self.p.tolerancia_cm:
            return self._pasar(VERIFICANDO, avanzado_cm, ahora)
        if self._muy_cerca_de_un_costado(izquierda, derecha):
            return self._pasar(VERIFICANDO, avanzado_cm, ahora)
        if self._aprender_velocidad(frente, avanzado_cm, ahora, atras=falta < 0):
            return self._trabado(avanzado_cm, ahora)
        return math.copysign(self.velocidad_min, falta), 0.0

    def _verificando(self, frente, izquierda, derecha, avanzado_cm, ahora):
        if ahora - self._desde < self.p.espera_quieto_s:
            return 0.0, 0.0
        corrimiento = corrimiento_necesario(izquierda, derecha, self.p, self.geo,
                                            self._umbral_abierto())
        if corrimiento == 0.0:
            self.etapa = TERMINADO
            return 0.0, 0.0
        if self.recentrados >= self.p.max_recentrados:
            return self._terminar('quede cerca de una pared: giro igual')
        self.recentrados += 1
        self._giro_recentrar, self._avance_cm = maniobra_para_correrse(
            corrimiento, self.p.angulo_recentrar)
        atras = retroceso_antes_de_recentrar(mediana(self._frentes), self._avance_cm,
                                             self.p.angulo_recentrar, self.p.distancia_parar_cm)
        if atras > 0:
            self._atras_cm = atras
            self._pasar(RECENTRANDO, avanzado_cm, ahora)
            self._fase = ATRAS
        else:
            self._girar_hacia_lo_libre(avanzado_cm, ahora)
        return 0.0, 0.0

    def _girar_hacia_lo_libre(self, avanzado_cm, ahora):
        self._girar_a(normalizar_angulo(self.cardinal + self._giro_recentrar), ahora,
                      despues=self._empezar_avance_inclinado, etapa=RECENTRANDO)

    def _empezar_avance_inclinado(self, avanzado_cm, ahora):
        self._pasar(RECENTRANDO, avanzado_cm, ahora)
        self._fase = ADELANTE

    def _recentrando(self, frente, izquierda, derecha, avanzado_cm, ahora):
        movido = abs(avanzado_cm - self._desde_cm)
        if self._fase == ATRAS:       # derecho para atras, a hacer lugar adelante
            if movido >= self._atras_cm:
                self._girar_hacia_lo_libre(avanzado_cm, ahora)
                return 0.0, 0.0
            if self._aprender_velocidad(frente, avanzado_cm, ahora, atras=True):
                self._girar_hacia_lo_libre(avanzado_cm, ahora)   # no puede mas: con lo que hay
                return 0.0, 0.0
            return -self.velocidad_min, 0.0
        # ADELANTE, inclinado hacia lo libre. Corta si el frente llega a distancia_parar
        llego = (frente is not None and math.isfinite(frente)
                 and frente <= self.p.distancia_parar_cm)
        if movido >= self._avance_cm or llego:
            self._avanzado_recentrar = movido
            self._girar_a(self.cardinal, ahora, despues=self._despues_de_recentrar,
                          etapa=RECENTRANDO)
            return 0.0, 0.0
        if self._aprender_velocidad(frente, avanzado_cm, ahora):
            return self._trabado(avanzado_cm, ahora)
        return self.velocidad_min, 0.0

    def _despues_de_recentrar(self, avanzado_cm, ahora):
        # Avanzar inclinado lo corrio para adelante: se vuelve a acomodar a lo largo
        if self.objetivo_frente is not None:
            self._pasar(YENDO, avanzado_cm, ahora)
        elif self.lado_puerta is not None:
            self._ajuste_cm = -self._avanzado_recentrar * math.cos(self.p.angulo_recentrar)
            self._pasar(AJUSTE, avanzado_cm, ahora)
        else:
            self._pasar(VERIFICANDO, avanzado_cm, ahora)

    # --- ayudas --------------------------------------------------------------------------

    def _girar_a(self, objetivo, ahora, despues, etapa):
        self.etapa = etapa
        self._giro = Giro(objetivo, 0, self.pg, ahora, self.ve_si_se_mueve)
        self._despues_del_giro = despues

    def _girando(self, angulo, avanzado_cm, ahora):
        orden = self._giro.paso(angulo, avanzado_cm, ahora)
        if not self._giro.termino():
            return orden
        if self._giro.aviso or self._giro.motivo:
            self.aviso = 'al acomodarme: ' + (self._giro.aviso or self._giro.motivo)
        self._giro = None
        self._despues_del_giro(avanzado_cm, ahora)
        return 0.0, 0.0

    def _pasar(self, etapa, avanzado_cm, ahora):
        self.etapa = etapa
        self._desde = ahora
        self._desde_cm = avanzado_cm
        self._ref = None
        self._yendo_falta = None
        self._quieto_ref = None
        return 0.0, 0.0

    def _terminar(self, aviso):
        self.etapa = TERMINADO
        self.aviso = aviso
        return 0.0, 0.0

    def _puerta_abierta(self, izquierda, derecha):
        lectura = izquierda if self.lado_puerta == IZQUIERDA else derecha
        if lectura is None:
            return False
        return lectura > self._umbral_abierto()

    def _umbral_abierto(self):
        """Un costado mas lejos que esto esta abierto: el ancho aprendido del pasillo,
        o umbral_abierto_sin_ancho_cm si no hay."""
        return self.ancho if self.ancho is not None else self.p.umbral_abierto_sin_ancho_cm

    def _muy_cerca_de_un_costado(self, izquierda, derecha):
        return any(c is not None and c < self.p.costado_minimo_cm for c in (izquierda, derecha))

    def _aprender_velocidad(self, frente, avanzado_cm, ahora, atras=False):
        """Si manda moverse y no cambia nada en sin_moverse_s, sube la velocidad
        minima un paso (hasta velocidad_max). Devuelve True si esta TRABADO: ya iba a
        velocidad_max y tampoco se movio, o iba para ATRAS y no se movio. Para atras
        no sube la velocidad: no hay sensor atras, lo mas probable es una pared, y
        empujarla mas fuerte solo recalienta los motores. Solo si se puede saber si
        se mueve."""
        if not self.ve_si_se_mueve:
            return False
        if frente is not None and math.isinf(frente):
            frente = None                  # sin eco: el frente no sirve de testigo
        if frente is None and not self.con_encoders:
            return False                   # nada dice si se mueve: no se puede saber
        medida = (frente, avanzado_cm)
        if self._ref is None or self._cambio(medida):
            self._ref, self._ref_t = medida, ahora
            return False
        if ahora - self._ref_t < self.p.sin_moverse_s:
            return False
        if atras:
            # Espera a haber mandado 3 veces la tolerancia: a 2 cm/s, en sin_moverse_s
            # solo se moveria 1 cm y el ruido no deja distinguirlo de estar quieto.
            ventana = 3 * self.p.tolerancia_cm / (self.velocidad_min * 100)
            return ahora - self._ref_t >= ventana
        if self.velocidad_min >= self.p.velocidad_max:
            return True
        self.velocidad_min = min(self.velocidad_min + self.p.paso_velocidad,
                                 self.p.velocidad_max)
        self._ref, self._ref_t = medida, ahora
        return False

    def _trabado(self, avanzado_cm, ahora):
        """Manda moverse y no se mueve ni a velocidad_max: deja de empujar."""
        self.aviso = 'trabado al acomodarme (%s): giro desde donde quede' % self.etapa
        if self.etapa == RECENTRANDO:      # quedo inclinado: primero se endereza
            self._girar_a(self.cardinal, ahora, despues=self._verificar, etapa=RECENTRANDO)
            return 0.0, 0.0
        return self._pasar(VERIFICANDO, avanzado_cm, ahora)

    def _verificar(self, avanzado_cm, ahora):
        self._pasar(VERIFICANDO, avanzado_cm, ahora)

    def _cambio(self, medida):
        frente, avanzado = medida
        frente_ref, avanzado_ref = self._ref
        cambio_frente = (frente is not None and frente_ref is not None
                         and abs(frente - frente_ref) >= self.p.tolerancia_cm)
        cambio_avance = (self.con_encoders
                         and abs(avanzado - avanzado_ref) >= self.p.tolerancia_cm)
        return cambio_frente or cambio_avance
