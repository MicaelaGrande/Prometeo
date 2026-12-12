# Acercarse a la bandeja de deposito (11/12/2026, pedido de Micaela).
#
# Solo logica, sin ROS: se prueba sin robot (test/test_bandeja.py). Lo usa el conductor
# con el pedido ACERCARSE_BANDEJA, que solo pide Mapeo al final de la vuelta CON cubo
# (la de Decision o el boton Volver), cuando la camara ve la bandeja adelante.
#
#   1. SIGUIENDO: lleva el CENTRO de la bandeja (deteccion kind 'box', color '' = la
#      bandeja entera) al centro de la imagen y avanza. No se alinea con la garra: la
#      garra se mueve despues al costado del color del cubo (eso lo hace el que suelta).
#   2. DERECHO: de cerca la camara deja de verla: sigue derecho y despacio, con el
#      ultrasonido de adelante.
#   3. ULTIMO: el frente marca frente_pegado_cm o menos (o, ya muy cerca, deja de tener
#      eco): avanza extra_cm mas con las ruedas y frena. Se tiene que pegar a la bandeja.
#   4. TERMINADO. Tambien termina si las ruedas dejan de avanzar (toco la bandeja).
#   BLOQUEADO: no la vio nunca, o anduvo derecho max_derecho_cm sin llegar.
# El freno por obstaculo de la ESP32 lo apaga Mapeo antes de pedir esto (si no, frena a
# unos 2 cm y la garra no llega). Distancias en cm, velocidades en m/s.

import math
from dataclasses import dataclass

from huggin_vision_msgs.msg import Detection

SIGUIENDO = 'siguiendo'
DERECHO = 'derecho'

# Al perder la bandeja puede andar derecho lo que mide el frente + esto (cm)
MARGEN_DERECHO_CM = 20.0
ULTIMO = 'ultimo'
TERMINADO = 'terminado'
BLOQUEADO = 'bloqueado'

# Con el frente por debajo de esto, quedarse sin eco es "ya esta pegado" (no "lejos")
FRENTE_MUY_CERCA_CM = 10.0


@dataclass
class ParametrosBandeja:
    velocidad: float               # m/s mientras la ve lejos
    velocidad_cerca: float         # m/s cerca y a ciegas (menos que el centrado del firmware)
    cerca_cm: float                # con el frente a menos de esto, va a velocidad_cerca
    ganancia_centrar: float        # rad/s por radian que el centro esta de costado
    giro_max: float                # rad/s
    confianza: float
    tiempo_sin_ver_s: float        # sin verla esto: sigue derecho
    frente_pegado_cm: float        # el ultrasonido no mide mucho menos que ~3 cm
    extra_cm: float                # lo que avanza de mas despues de frente_pegado_cm
    max_derecho_cm: float          # a ciegas, si anda mas que esto sin pegarse: BLOQUEADO
    quieto_s: float                # pidiendo avanzar y las ruedas no avanzan esto: toco
    movimiento_minimo_cm: float


def bandeja_entera(detecciones, confianza_minima):
    """A donde apuntar en la bandeja: el panel VERDE (el del medio) si se ve; si no, la
    bandeja entera (kind box, color ''). La mas confiable, o None.
    12/12 (Micaela): siguiendo la bandeja entera muchas veces encaraba el rojo."""
    def de_color(color):
        return [d for d in detecciones or []
                if d.kind == Detection.KIND_BOX and d.color == color
                and d.confidence >= confianza_minima and d.pose.position.x > 0]
    bandejas = de_color('green') or de_color('')
    if not bandejas:
        return None
    return max(bandejas, key=lambda d: d.confidence)


class AcercarBandeja:
    """Lleva el robot hasta pegarse al centro de la bandeja. Se usa llamando a paso()."""

    def __init__(self, p, ahora):
        self.p = p
        self.etapa = SIGUIENDO
        self.motivo = ''
        self.avisos = []
        self._inicio = ahora
        self._visto_t = None           # la ultima vez que la vio (None = nunca)
        self._desde_cm = 0.0           # donde empezo la etapa DERECHO / ULTIMO
        self._limite_derecho_cm = 0.0  # cuanto puede andar derecho (11/12: segun el frente)
        self._ultimo_frente = None     # la ultima lectura con eco
        self._quieto = (ahora, 0.0)    # (hora, cm) desde que no avanza
        self._giro = 0.0               # el ultimo giro para centrarla
        self._avanzando = False        # el paso anterior pidio avanzar

    def termino(self):
        return self.etapa in (TERMINADO, BLOQUEADO)

    def paso(self, detecciones, frente, avanzado_cm, ahora):
        """(avance m/s, giro rad/s). detecciones: lo nuevo de vision (o None);
        frente en cm (inf = sin eco, None = sin dato); avanzado_cm desde que empezo."""
        if self.termino():
            return 0.0, 0.0
        orden = self._paso(detecciones, frente, avanzado_cm, ahora)
        self._avanzando = orden[0] > 0
        return orden

    def _paso(self, detecciones, frente, avanzado_cm, ahora):
        bandeja = bandeja_entera(detecciones, self.p.confianza)
        if bandeja is not None:
            self._visto_t = ahora

        if self.etapa != ULTIMO and self._pegado(frente):
            self.etapa = ULTIMO
            self._desde_cm = avanzado_cm
        if frente is not None and not math.isinf(frente):
            self._ultimo_frente = frente

        if self.etapa == ULTIMO:
            if avanzado_cm - self._desde_cm >= self.p.extra_cm:
                return self._terminar(TERMINADO)
            return self._avanzar(self.p.velocidad_cerca, 0.0, avanzado_cm, ahora)

        if self.etapa == SIGUIENDO:
            if self._visto_t is None:
                if ahora - self._inicio > 2 * self.p.tiempo_sin_ver_s:
                    self.motivo = 'no veo la bandeja'
                    return self._terminar(BLOQUEADO)
                return 0.0, 0.0
            if ahora - self._visto_t > self.p.tiempo_sin_ver_s:
                self.etapa = DERECHO
                self._desde_cm = avanzado_cm
                # 11/12: la perdio con el frente a 65 cm y los 60 fijos no alcanzaron. Puede
                # andar lo que mide el frente (+ margen), y nunca menos que max_derecho_cm
                self._limite_derecho_cm = self.p.max_derecho_cm
                if frente is not None and not math.isinf(frente):
                    self._limite_derecho_cm = max(self.p.max_derecho_cm, frente + MARGEN_DERECHO_CM)
                self.avisos.append('bandeja: la camara ya no la ve, sigo derecho con el frente')
            elif bandeja is not None:
                x, y = bandeja.pose.position.x, bandeja.pose.position.y
                self._giro = max(-self.p.giro_max,
                                 min(self.p.giro_max, self.p.ganancia_centrar * math.atan2(y, x)))
        if self.etapa == DERECHO:
            if avanzado_cm - self._desde_cm > self._limite_derecho_cm:
                self.motivo = 'anduve %.0f cm a ciegas y no me pegue' % self._limite_derecho_cm
                return self._terminar(BLOQUEADO)
            # 11/12: derecho tambien va rapido mientras el frente esta lejos (antes iba
            # despacio desde que la camara la perdia, a ~65 cm)
            lejos = frente is None or math.isinf(frente) or frente > self.p.cerca_cm
            return self._avanzar(self.p.velocidad if lejos else self.p.velocidad_cerca, 0.0,
                                 avanzado_cm, ahora)
        lejos = frente is None or math.isinf(frente) or frente > self.p.cerca_cm
        velocidad = self.p.velocidad if lejos else self.p.velocidad_cerca
        return self._avanzar(velocidad, self._giro, avanzado_cm, ahora)

    # --- ayudas ---------------------------------------------------------------------

    def _pegado(self, frente):
        if frente is None:
            return False
        if math.isinf(frente):
            # Sin eco: pegado solo si lo ultimo que midio ya era muy cerca
            return self._ultimo_frente is not None and self._ultimo_frente < FRENTE_MUY_CERCA_CM
        return frente <= self.p.frente_pegado_cm

    def _avanzar(self, avance, giro, avanzado_cm, ahora):
        """Avanza, y si las ruedas no se mueven en quieto_s es que ya toco la bandeja."""
        if not self._avanzando:
            self._quieto = (ahora, avanzado_cm)    # recien arranca: el reloj empieza aca
        hora, cm = self._quieto
        if avanzado_cm - cm >= self.p.movimiento_minimo_cm:
            self._quieto = (ahora, avanzado_cm)
        elif ahora - hora >= self.p.quieto_s:
            self.avisos.append('bandeja: las ruedas no avanzan, ya toque')
            return self._terminar(TERMINADO)
        return avance, giro

    def _terminar(self, etapa):
        self.etapa = etapa
        return 0.0, 0.0
