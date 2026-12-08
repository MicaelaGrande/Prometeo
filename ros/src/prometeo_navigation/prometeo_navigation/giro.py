# El giro del mover, con la escalera de rescate (parte 1 del mover nuevo, 2026-12-01).
#
# Solo logica, sin ROS: se prueba sin robot (test/test_giro.py). El nodo crea un Giro
# cada vez que tiene que girar y, en cada vuelta de su reloj, le pasa lo que mide;
# el Giro contesta la orden para las ruedas (avance m/s, giro rad/s).
#
# Quien mide el angulo (elegir_fuente): MANDA LA IMU. Los encoders y el tiempo son
# la ultima opcion, solo si la IMU no esta LISTA; el nodo avisa en el panel cuando
# no se usa la IMU. Al Giro no le importa de donde viene el angulo.
#
# La escalera (en la competencia nadie puede tocar el robot: se salva solo):
#   1. GIRANDO -> en +-tolerancia frena y pasa a MIRANDO (quieto). Si da bien,
#      TERMINADO; si no, corrige (gira lo que falta, para cualquier lado).
#   2. Si oscila (el error cambia de signo dos veces) o se le acaban las
#      correcciones: modo SUAVE (menos ganancia y menos velocidad maxima).
#      Si en modo suave tampoco llega: BLOQUEADO.
#   3. Si no se mueve (manda girar y el angulo no cambia): DESPEGANDO, retrocede
#      unos cm (no hay sensor atras, pero viene de ahi: hay lugar). Intentos cortos:
#      NUNCA mas fuerza, contra una pared se queman los motores.
#   4. Si sigue trabado: SACUDIENDO, gira un poco para el lado contrario.
#   5. Si se acaban los despegues, las sacudidas o el tiempo: BLOQUEADO + motivo.
#      PERO si quedo cerca (error <= tolerancia_aceptable, 15 grados), lo acepta:
#      TERMINADO con un aviso de "giro impreciso" para el panel. El proximo giro
#      apunta al cardinal y el centrado del firmware lo endereza al avanzar, asi no
#      abandona un camino bueno por unos grados (decidido 01/12).
#
# Inercia (adaptativo): al frenar, el robot sigue girando un poco. Cada vez que mira
# quieto, el Giro mide cuanto siguio (anticipo) y en el proximo intento frena ese
# tanto ANTES. Si lo que falta ya es menor que el anticipo, da un solo empujon.
# El anticipo se aprende SOLO de frenadas desde rapido (girando hace tiempo_rapido_s o
# mas): robot real 03/12, desde rapido seguia 21-31 grados y despues de un empujon
# pocos. Si aprendia del empujon (siempre el ultimo del giro), en el giro siguiente
# frenaba tarde y se pasaba ~30 grados.
#
# Empujon (robot real 03/12: tarda 0.6-0.8 s en arrancar y sigue 25-40 grados despues
# de frenar): un empujon de tiempo fijo no sirve (50 ms no lo mueve; mas tiempo lo
# pasa). El empujon dura HASTA QUE SE MUEVE (sin_moverse, 2 grados) y ahi frena: es el
# giro mas chico que puede hacer. Lo que giro en total se aprende (giro_por_empujon)
# y si corregir lo dejaria mas lejos que ahora (error < la mitad de un empujon) y ya
# esta dentro de tolerancia_aceptable, no corrige: lo acepta como "giro impreciso".
# Angulos en radianes (+ izquierda); distancias en cm; tiempos en segundos.

import math
from dataclasses import dataclass

from prometeo_navigation.maniobras import (
    angulo_por_encoders, error_de_giro, giro_terminado, normalizar_angulo, velocidad_de_giro)

# De donde sale el angulo, en orden de preferencia
FUENTE_IMU = 'imu'
FUENTE_ENCODERS = 'encoders'
FUENTE_TIEMPO = 'tiempo'

# Etapas
GIRANDO = 'girando'
MIRANDO = 'mirando'
DESPEGANDO = 'despegando'
SACUDIENDO = 'sacudiendo'
TERMINADO = 'terminado'
BLOQUEADO = 'bloqueado'

# Motivos de BLOQUEADO (van al aviso del panel)
NO_SE_MUEVE = 'no se mueve'
NO_LLEGA = 'no llega a la tolerancia'
SIN_TIEMPO = 'se acabo el tiempo del giro'


# Una frenada cuenta como "desde rapido" (para aprender el anticipo) si venia girando
# al menos esto sin parar. El robot real tarda 0.6-0.8 s en arrancar (03/12).
TIEMPO_RAPIDO_S = 1.0

def elegir_fuente(imu_lista, encoders_frescos):
    """La IMU manda. Encoders solo sin IMU; el tiempo, como ultima opcion."""
    if imu_lista:
        return FUENTE_IMU
    if encoders_frescos:
        return FUENTE_ENCODERS
    return FUENTE_TIEMPO


class VigiaImu:
    """Se da cuenta de que la IMU se congelo mirando las ruedas y la IMU juntas.

    Prueba 08/12 14:59, giro en el 7: el ultimo angulo llego a las 12.923 y despues no
    llego nada; el firmware la marco PERDIDA 0,8 s despues. Mientras tanto el mover
    usaba el ultimo valor, creia que no terminaba de girar y se paso hasta chocar.

    Como distingue:
      - IMU viva: el firmware manda un valor nuevo al cambiar 1 grado y, aunque este
        quieta, cada 200 ms (IMU_PUBLICAR_MAX_MS). Si el robot esta trabado de verdad
        (ruedas patinando) igual llegan valores nuevos: eso es "trabado" (Giro).
      - IMU congelada: las ruedas giran (lados en contra, a mas de ruedas_min m/s) y
        no llega ningun valor nuevo durante segundos (mas que esos 200 ms).
    Mientras no llegan valores nuevos suma lo que giraron las ruedas (encoders) desde
    el ultimo: angulo_estimado() = ultimo de la IMU + eso. Asi, al pasar a encoders, no
    se pierde lo que giro antes de darse cuenta.
    Vuelve a confiar en cuanto llega un valor distinto. segundos = 0: apagado.
    """

    def __init__(self, segundos, ruedas_min, separacion_efectiva_cm):
        self.segundos = segundos
        self.ruedas_min = ruedas_min
        self.separacion = separacion_efectiva_cm
        self.congelada = False
        self._ultimo = None          # el ultimo valor de la IMU (grados)
        self._giro_desde = 0.0       # rad que giraron las ruedas desde ese valor
        self._girando_desde = None   # hora desde la que giran las ruedas sin valor nuevo

    def paso(self, imu_grados, ruedas, dt, ahora):
        """True si la IMU esta congelada. ruedas: (izq, der) m/s o None."""
        if imu_grados is not None and imu_grados != self._ultimo:
            self._ultimo = imu_grados        # llego un valor nuevo: la IMU esta viva
            self._giro_desde = 0.0
            self._girando_desde = None
            self.congelada = False
            return False
        girando = False
        if ruedas is not None:
            izq, der = (v * dt * 100 for v in ruedas)
            self._giro_desde += angulo_por_encoders(izq, der, self.separacion)
            girando = abs(ruedas[1] - ruedas[0]) / 2 >= self.ruedas_min
        if self.congelada or self.segundos <= 0 or self._ultimo is None:
            return self.congelada
        if not girando:
            self._girando_desde = None
            return False
        if self._girando_desde is None:
            self._girando_desde = ahora
        self.congelada = ahora - self._girando_desde >= self.segundos
        return self.congelada

    def angulo_estimado(self):
        """El ultimo de la IMU + lo que giraron las ruedas desde entonces (rad), o None."""
        if self._ultimo is None:
            return None
        return normalizar_angulo(math.radians(self._ultimo) + self._giro_desde)


def puede_ver_si_se_mueve(fuente):
    """Con el tiempo el angulo 'avanza' igual aunque este trabado: no sirve para saberlo.

    OJO con los encoders: si las ruedas patinan contra una pared cuentan como que
    se mueve. Por eso manda la IMU.
    """
    return fuente != FUENTE_TIEMPO


@dataclass
class ParametrosGiro:
    """Los valores de partida.yaml, ya en radianes (el nodo los convierte)."""
    tolerancia: float               # rad (5 grados)
    tolerancia_aceptable: float     # rad (15): si no logra la tolerancia, acepta hasta esto y avisa
    espera_quieto_s: float          # quieto antes de mirar
    max_correcciones: int
    factor_suave: float             # cuanto bajan ganancia y velocidad maxima si oscila
    ganancia: float                 # rad/s por rad que falta
    giro_min: float                 # rad/s: menos no mueve las ruedas (no baja en suave)
    giro_max: float                 # rad/s
    margen_media_vuelta: float      # rad
    sin_moverse: float              # rad: si cambia menos que esto...
    sin_moverse_s: float            # ...en este tiempo, esta trabado
    despegue_cm: float
    velocidad_despegue: float       # m/s hacia atras
    tiempo_max_despegue_s: float    # si no logra retroceder en este tiempo, sigue la escalera
    max_despegues: int
    sacudida: float                 # rad, para el lado contrario
    max_sacudidas: int
    tiempo_max_s: float             # presupuesto total del giro


class Giro:
    """Un giro hasta el rumbo objetivo. Se usa llamando a paso() en cada vuelta."""

    def __init__(self, objetivo, sentido, parametros, ahora, ve_si_se_mueve=True,
                 anticipo=0.0, giro_por_empujon=0.0):
        self.objetivo = objetivo          # rad, de maniobras.rumbo_objetivo
        self.sentido = sentido            # +1 / -1 en la media vuelta, 0 si no importa
        self.p = parametros
        self.ve_si_se_mueve = ve_si_se_mueve
        self.inicio = ahora
        self.etapa = GIRANDO
        self.motivo = ''                  # por que se bloqueo
        self.aviso = ''                   # para el panel si termino impreciso
        self.correcciones = 0
        self.suave = False
        self.despegues = 0
        self.sacudidas = 0
        self._signos = []                 # signo del error en cada MIRANDO
        self._desde = ahora               # cuando empezo la etapa actual
        self._ultimo_error = 0.0
        # rad que sigue girando al frenar. Se aprende en cada giro; el mover pasa lo
        # aprendido en los giros anteriores para que un giro chiquito ya lo sepa.
        self.anticipo = anticipo
        self._angulo_al_frenar = None
        self._ultima_velocidad = 0.0
        self._girando_desde = None        # desde cuando manda girar sin parar (None = no)
        self._frenada_rapida = False      # la ultima frenada fue desde rapido
        self._empujon_dado = False
        # rad que gira un empujon en total (con lo que sigue al frenar). 0 = no se sabe.
        # Como el anticipo, el mover pasa lo aprendido en los giros anteriores.
        self.giro_por_empujon = giro_por_empujon
        self._empujon_desde = None        # angulo al empezar el empujon (None = no hay)
        self._vigilar(None, ahora)

    # --- lo que usa el nodo ---------------------------------------------------

    def termino(self):
        return self.etapa in (TERMINADO, BLOQUEADO)

    def paso(self, angulo, avanzado_cm, ahora):
        """(avance m/s, giro rad/s) para este momento.

        angulo: rumbo actual (rad). avanzado_cm: lo avanzado desde que empezo el
        giro (negativo = retrocedio); solo se usa para despegarse.
        """
        if self.termino():
            return 0.0, 0.0
        if ahora - self.inicio > self.p.tiempo_max_s:
            return self._bloquear(SIN_TIEMPO, angulo)
        if self.etapa == GIRANDO:
            return self._girando(angulo, avanzado_cm, ahora)
        if self.etapa == MIRANDO:
            return self._mirando(angulo, ahora)
        if self.etapa == DESPEGANDO:
            return self._despegando(angulo, avanzado_cm, ahora)
        return self._sacudiendo(angulo, avanzado_cm, ahora)

    # --- etapas ---------------------------------------------------------------

    def _girando(self, angulo, avanzado_cm, ahora):
        error = error_de_giro(self.objetivo, angulo, self.sentido, self.p.margen_media_vuelta)
        self._ultimo_error = error
        if giro_terminado(error, self.p.tolerancia):
            return self._frenar_y_mirar(angulo, ahora)
        if self._empujon_desde is not None:
            return self._empujando(angulo, avanzado_cm, ahora)
        if abs(error) <= self.anticipo:
            # Si frena ahora, la inercia lo lleva hasta el objetivo
            if self._empujon_dado or self._ultima_velocidad != 0.0:
                return self._frenar_y_mirar(angulo, ahora)
            # Arranca parado y falta menos que el anticipo: un solo empujon
            self._empujon_dado = True
            self._empujon_desde = angulo
            self._empujon_signo = math.copysign(1, error)
            return self._empujando(angulo, avanzado_cm, ahora)
        if self._trabado(angulo, ahora):
            return self._subir_escalon(angulo, avanzado_cm, ahora)
        if self._ultima_velocidad == 0.0:
            self._girando_desde = ahora
        self._ultima_velocidad = self._velocidad(error)
        return 0.0, self._ultima_velocidad

    def _empujando(self, angulo, avanzado_cm, ahora):
        """El empujon: giro_min hasta que el angulo cambia sin_moverse, y frena."""
        if abs(normalizar_angulo(angulo - self._empujon_desde)) >= self.p.sin_moverse:
            return self._frenar_y_mirar(angulo, ahora)
        if self._trabado(angulo, ahora):
            self._empujon_desde = None
            return self._subir_escalon(angulo, avanzado_cm, ahora)
        self._ultima_velocidad = self._empujon_signo * self.p.giro_min
        return 0.0, self._ultima_velocidad

    def _mirando(self, angulo, ahora):
        if ahora - self._desde < self.p.espera_quieto_s:
            return 0.0, 0.0
        self._aprender_inercia(angulo)
        error = error_de_giro(self.objetivo, angulo, self.sentido, self.p.margen_media_vuelta)
        if giro_terminado(error, self.p.tolerancia):
            self.etapa = TERMINADO
            return 0.0, 0.0
        # Corregir lo dejaria mas lejos que ahora: el giro mas chico que puede hacer (un
        # empujon) es mas del doble de lo que falta. Si ya es aceptable, se queda.
        if (self.giro_por_empujon >= 2 * abs(error)
                and abs(error) <= self.p.tolerancia_aceptable):
            self.etapa = TERMINADO
            self.aviso = ('giro impreciso: quedo a %.0f grados (un empujon gira %.0f: '
                          'corregir lo pasaria mas)' % (
                              math.degrees(abs(error)), math.degrees(self.giro_por_empujon)))
            return 0.0, 0.0
        # Hay que corregir
        self._signos.append(math.copysign(1, error))
        self.correcciones += 1
        if not self.suave and (self._oscila() or self.correcciones > self.p.max_correcciones):
            self.suave = True
            self.correcciones = 0
        elif self.correcciones > self.p.max_correcciones:
            return self._bloquear(NO_LLEGA, angulo)
        return self._pasar(GIRANDO, ahora, angulo)

    def _despegando(self, angulo, avanzado_cm, ahora):
        if self._despegue_desde - avanzado_cm >= self.p.despegue_cm:
            return self._pasar(GIRANDO, ahora, angulo)
        if ahora - self._desde > self.p.tiempo_max_despegue_s:
            return self._subir_escalon(angulo, avanzado_cm, ahora)   # ni para atras va
        return -self.p.velocidad_despegue, 0.0

    def _sacudiendo(self, angulo, avanzado_cm, ahora):
        error = normalizar_angulo(self._sacudida_objetivo - angulo)
        if giro_terminado(error, self.p.tolerancia):
            return self._pasar(GIRANDO, ahora, angulo)
        if self._trabado(angulo, ahora):
            return self._subir_escalon(angulo, avanzado_cm, ahora)
        return 0.0, self._velocidad(error)

    # --- ayudas -----------------------------------------------------------------

    def _frenar_y_mirar(self, angulo, ahora):
        if self._ultima_velocidad != 0.0:
            self._angulo_al_frenar = angulo
            self._sentido_al_frenar = math.copysign(1, self._ultima_velocidad)
            self._frenada_rapida = (self._empujon_desde is None
                                    and self._girando_desde is not None
                                    and ahora - self._girando_desde >= TIEMPO_RAPIDO_S)
        self._girando_desde = None
        return self._pasar(MIRANDO, ahora)

    def _aprender_inercia(self, angulo):
        """Cuanto siguio girando desde que freno (en el sentido en que iba). Si fue un
        empujon, tambien cuanto giro en total (giro_por_empujon)."""
        if self._empujon_desde is not None:
            self.giro_por_empujon = abs(normalizar_angulo(angulo - self._empujon_desde))
            self._empujon_desde = None
        if self._angulo_al_frenar is None:
            return
        siguio = normalizar_angulo(angulo - self._angulo_al_frenar) * self._sentido_al_frenar
        if self._frenada_rapida:       # de un empujon no: se aprende en giro_por_empujon
            self.anticipo = max(0.0, siguio)
        self._angulo_al_frenar = None

    def _velocidad(self, error):
        factor = self.p.factor_suave if self.suave else 1.0
        return velocidad_de_giro(error, self.p.ganancia * factor, self.p.giro_min,
                                 max(self.p.giro_min, self.p.giro_max * factor),
                                 self.p.tolerancia)

    def _vigilar(self, angulo, ahora):
        """Empieza a mirar si se mueve desde este angulo."""
        self._ref_angulo = angulo
        self._ref_t = ahora

    def _trabado(self, angulo, ahora):
        """True si manda girar y el angulo no cambia hace sin_moverse_s."""
        if not self.ve_si_se_mueve:
            return False
        if self._ref_angulo is None or abs(normalizar_angulo(
                angulo - self._ref_angulo)) >= self.p.sin_moverse:
            self._vigilar(angulo, ahora)
            return False
        return ahora - self._ref_t >= self.p.sin_moverse_s

    def _oscila(self):
        """El error cambio de signo dos veces: se pasa de un lado y del otro."""
        cambios = sum(1 for a, b in zip(self._signos, self._signos[1:]) if a != b)
        return cambios >= 2

    def _subir_escalon(self, angulo, avanzado_cm, ahora):
        """Trabado: despegarse, despues sacudirse, despues BLOQUEADO."""
        if self.despegues < self.p.max_despegues:
            self.despegues += 1
            self._despegue_desde = avanzado_cm
            return self._pasar(DESPEGANDO, ahora)
        if self.sacudidas < self.p.max_sacudidas:
            self.sacudidas += 1
            lado = math.copysign(1, self._ultimo_error) if self._ultimo_error else 1
            self._sacudida_objetivo = normalizar_angulo(angulo - lado * self.p.sacudida)
            return self._pasar(SACUDIENDO, ahora, angulo)
        return self._bloquear(NO_SE_MUEVE, angulo)

    def _pasar(self, etapa, ahora, angulo=None):
        self.etapa = etapa
        self._desde = ahora
        self._ultima_velocidad = 0.0
        self._empujon_dado = False
        self._vigilar(angulo, ahora)
        return 0.0, 0.0     # cada cambio de etapa arranca frenado

    def _bloquear(self, motivo, angulo):
        """BLOQUEADO, salvo que haya quedado cerca: ahi lo acepta y avisa."""
        error = error_de_giro(self.objetivo, angulo, 0, self.p.margen_media_vuelta)
        if abs(error) <= self.p.tolerancia_aceptable:
            self.etapa = TERMINADO
            self.aviso = 'giro impreciso: quedo a %.0f grados (%s)' % (
                math.degrees(abs(error)), motivo)
            return 0.0, 0.0
        self.etapa = BLOQUEADO
        self.motivo = motivo
        return 0.0, 0.0
