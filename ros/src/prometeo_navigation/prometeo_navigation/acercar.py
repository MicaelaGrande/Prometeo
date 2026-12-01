# Acercarse al cubo (parte 4 del mover nuevo, 2026-12-01). Opcion B, elegida por
# Micaela: acercarse con el cubo CENTRADO y girar una vez, parado, al final.
#
# Solo logica, sin ROS: se prueba sin robot (test/test_acercar.py). Como las otras
# partes: el nodo crea un Acercar y le pasa lo que ve y mide en cada vuelta.
#
#   1. SIGUIENDO: lleva el cubo al centro de la imagen y avanza, cada vez mas lento.
#      Si el PID del firmware lo corre un poco, no importa: vuelve a apuntar al cubo.
#   2. A distancia_para_alinear (todavia lo ve) FRENA.
#   3. ALINEANDO: gira, PARADO y con la IMU, el angulo chiquito que deja el cubo en
#      la linea de la garra (maniobras.giro_para_la_garra). Parado, el PID del
#      firmware esta apagado: no se pisan. La tolerancia sale de la de la garra.
#   4. VERIFICANDO: quieto, mira con la camara si quedo alineado; si no, corrige.
#   5. A_CIEGAS: avanza derecho y despacio (el firmware no centra) lo que falta,
#      con los encoders; el frente es testigo solo si mide lo esperado hasta el
#      cilindro (si lo pierde, NO se cree que hay lugar). Nunca deja que el cubo
#      quede mas cerca que el frente del robot + el cilindro (lo chocaria).
#   6. TERMINADO: sigue la garra a mano (Decision).
# Si lo pierde de vista, BUSCA de menos riesgo a mas: quieto; girar hacia donde lo
# vio por ultima vez; enderezarse al cardinal y retroceder por el pasillo (por donde
# vino, vigilando los costados); mirar de nuevo. Si no aparece: BLOQUEADO (Decision
# lo cuenta como No pude). Sin tiempo total: cada etapa tiene su limite de intentos.
# Solo sigue cubos del color pedido (el de las flechas). Distancias en cm.

import math
from collections import deque
from dataclasses import dataclass, replace

from prometeo_navigation.acomodar import mediana
from prometeo_navigation.giro import Giro
from prometeo_navigation.maniobras import (
    cubo_mas_cercano, giro_para_la_garra, normalizar_angulo)

# Etapas
SIGUIENDO = 'siguiendo'
ALINEANDO = 'alineando'
VERIFICANDO = 'verificando'
A_CIEGAS = 'a_ciegas'
BUSCANDO = 'buscando'
TERMINADO = 'terminado'
BLOQUEADO = 'bloqueado'

# Pasos de la busqueda, de menos riesgo a mas
ESPERAR = 'esperar'
MIRAR_AL_LADO = 'mirar_al_lado'
ENDEREZARSE = 'enderezarse'
RETROCEDER = 'retroceder'
MIRAR_OTRA_VEZ = 'mirar_otra_vez'
PASOS_DE_BUSQUEDA = (ESPERAR, MIRAR_AL_LADO, ENDEREZARSE, RETROCEDER, MIRAR_OTRA_VEZ)


@dataclass
class ParametrosAcercar:
    velocidad: float                # m/s siguiendo el cubo
    velocidad_min: float            # m/s
    velocidad_a_ciegas: float       # m/s, menos que el umbral del centrado del firmware
    ganancia_centrar: float         # rad/s por rad que el cubo esta de costado
    giro_max: float                 # rad/s
    angulo_max_avanzando: float     # rad: mas de costado, gira sin avanzar
    frenar_desde_cm: float          # antes de alinear, frena desde esto
    distancia_para_alinear_cm: float  # desde el centro; mas lejos que la zona ciega
    confianza_cubo: float
    lecturas_cubo: int              # mediana de las ultimas posiciones (ruido de vision)
    tiempo_sin_ver_s: float         # sin ver el cubo esto: lo perdio
    espera_quieto_s: float
    max_alineaciones: int
    max_a_ciegas_cm: float          # si al perderlo falta mas que esto, lo busca
    giro_busqueda: float            # rad
    retroceso_busqueda_cm: float
    velocidad_retroceso: float      # m/s
    costado_minimo_cm: float
    max_busquedas: int
    radio_cilindro_cm: float        # PROVISORIO (Gazebo: 2): el cubo esta arriba de un cilindro
    margen_cilindro_cm: float
    tolerancia_testigo_cm: float    # el frente "ve el cilindro" si mide lo esperado +- esto


@dataclass
class Garra:
    """Donde tiene que quedar el cubo, desde el centro (robot.yaml)."""
    al_costado_cm: float            # a la izquierda
    adelante_cm: float
    tolerancia_cm: float
    frente_robot_cm: float          # del centro al frente del robot (largo / 2)
    frente_sensor_cm: float         # del centro a la cara del ultrasonido de adelante


def rotar(x, y, angulo):
    """Donde queda un punto visto desde el robot despues de que el robot giro 'angulo'."""
    c, s = math.cos(angulo), math.sin(angulo)
    return x * c + y * s, -x * s + y * c


def parada_del_cubo(garra, p):
    """A cuanto adelante del centro tiene que quedar el cubo: donde agarra la garra,
    pero nunca tan cerca que el robot choque el cilindro."""
    return max(garra.adelante_cm, garra.frente_robot_cm + p.radio_cilindro_cm
               + p.margen_cilindro_cm)


def tolerancia_angular(garra, distancia):
    """Cuanto puede errar el giro chiquito: lo que da garra.tolerancia de costado."""
    return math.asin(min(1.0, garra.tolerancia_cm / max(distancia, garra.tolerancia_cm)))


def frente_esperado(x, y, garra, p):
    """Lo que mediria el ultrasonido de adelante hasta el cilindro en (x, y)."""
    return math.hypot(x - garra.frente_sensor_cm, y) - p.radio_cilindro_cm


class Acercar:
    """Lleva el cubo hasta la garra. Se usa llamando a paso()."""

    def __init__(self, p, garra, parametros_giro, color, cardinal, ahora,
                 ve_si_se_mueve=True, anticipo=0.0):
        self.p = p
        self.garra = garra
        self.pg = parametros_giro
        self.color = color                 # '' = cualquiera
        self.cardinal = cardinal           # el guardado antes de ACERCARSE
        self.ve_si_se_mueve = ve_si_se_mueve
        self.anticipo = anticipo           # inercia aprendida (se actualiza)
        self.etapa = SIGUIENDO
        self.motivo = ''
        self.avisos = []
        self.alineaciones = 0
        self.busquedas = 0
        self._posiciones = deque(maxlen=p.lecturas_cubo)
        self._cubo = None                  # (x, y) cm, con lo avanzado y el rumbo de ese momento
        self._visto_t = ahora
        self._desde = ahora
        self._giro = None

    def termino(self):
        return self.etapa in (TERMINADO, BLOQUEADO)

    # --- lo que usa el nodo -----------------------------------------------------

    def paso(self, angulo, detecciones, frente, izquierda, derecha, avanzado_cm, ahora):
        """(avance m/s, giro rad/s). detecciones: lo que mando vision desde el paso
        anterior (None o [] si no llego nada nuevo); avanzado_cm desde que empezo."""
        if self.termino():
            return 0.0, 0.0
        visto = self._ver(detecciones, angulo, avanzado_cm, ahora)
        if self.etapa == SIGUIENDO:
            return self._siguiendo(visto, angulo, avanzado_cm, ahora)
        if self.etapa == ALINEANDO:
            return self._alineando(angulo, avanzado_cm, ahora)
        if self.etapa == VERIFICANDO:
            return self._verificando(angulo, avanzado_cm, ahora)
        if self.etapa == A_CIEGAS:
            return self._a_ciegas(visto, angulo, frente, avanzado_cm, ahora)
        return self._buscando(visto, angulo, izquierda, derecha, avanzado_cm, ahora)

    # --- ver el cubo -----------------------------------------------------------------

    def _ver(self, detecciones, angulo, avanzado_cm, ahora):
        cubo = cubo_mas_cercano(detecciones or [], self.p.confianza_cubo, self.color)
        if cubo is None:
            return False
        self._posiciones.append((cubo.pose.position.x * 100, cubo.pose.position.y * 100,
                                 avanzado_cm, angulo))
        self._cubo = self._posiciones[-1]
        self._visto_t = ahora
        return True

    def cubo_ahora(self, angulo, avanzado_cm):
        """Donde deberia estar el cubo ahora (cm, desde el centro), con la ultima vez
        que lo vio, lo que avanzo y lo que giro desde entonces. None si nunca lo vio."""
        if self._cubo is None:
            return None
        # Cada vista llevada a "ahora"; la mediana saca el ruido de vision
        vistas = list(self._posiciones) or [self._cubo]
        llevadas = [self._llevar(v, angulo, avanzado_cm) for v in vistas]
        return mediana([q[0] for q in llevadas]), mediana([q[1] for q in llevadas])

    @staticmethod
    def _llevar(vista, angulo, avanzado_cm):
        x, y, avanzado_entonces, angulo_entonces = vista
        x -= avanzado_cm - avanzado_entonces       # aproximado: como si hubiera avanzado derecho
        return rotar(x, y, normalizar_angulo(angulo - angulo_entonces))

    def _lo_perdio(self, ahora):
        return ahora - self._visto_t > self.p.tiempo_sin_ver_s

    # --- etapas ---------------------------------------------------------------------

    def _siguiendo(self, visto, angulo, avanzado_cm, ahora):
        if self._lo_perdio(ahora) or self._cubo is None:
            if self._lo_perdio(ahora):
                return self._empezar_busqueda(angulo, avanzado_cm, ahora)
            return 0.0, 0.0
        x, y = self.cubo_ahora(angulo, avanzado_cm)
        distancia = math.hypot(x, y)
        if distancia <= self.p.distancia_para_alinear_cm:
            return self._empezar_alinear(angulo, avanzado_cm, ahora)
        desvio = math.atan2(y, x)
        giro = max(-self.p.giro_max, min(self.p.giro_max, self.p.ganancia_centrar * desvio))
        if abs(desvio) > self.p.angulo_max_avanzando:
            return 0.0, giro
        falta = distancia - self.p.distancia_para_alinear_cm
        avance = self.p.velocidad if falta >= self.p.frenar_desde_cm else max(
            self.p.velocidad_min, self.p.velocidad * falta / self.p.frenar_desde_cm)
        return avance, giro

    def _empezar_alinear(self, angulo, avanzado_cm, ahora):
        x, y = self.cubo_ahora(angulo, avanzado_cm)
        giro = giro_para_la_garra(x, y, self.garra.al_costado_cm)
        if giro is None:     # mas cerca que la garra: no se puede alinear girando
            return self._empezar_a_ciegas(angulo, avanzado_cm, ahora, 'cubo demasiado cerca')
        self.alineaciones += 1
        tolerancia = tolerancia_angular(self.garra, math.hypot(x, y))
        pg = replace(self.pg, tolerancia=tolerancia, tolerancia_aceptable=2 * tolerancia)
        self._giro = Giro(normalizar_angulo(angulo + giro), 0, pg, ahora,
                          self.ve_si_se_mueve, self.anticipo)
        self.etapa = ALINEANDO
        return 0.0, 0.0

    def _alineando(self, angulo, avanzado_cm, ahora):
        orden = self._giro.paso(angulo, avanzado_cm, ahora)
        if not self._giro.termino():
            return orden
        self.anticipo = self._giro.anticipo
        if self._giro.aviso or self._giro.motivo:
            self.avisos.append('alineando con la garra: ' + (self._giro.aviso or self._giro.motivo))
        self._giro = None
        self.etapa = VERIFICANDO
        self._desde = ahora
        self._visto_t_antes = self._visto_t
        return 0.0, 0.0

    def _verificando(self, angulo, avanzado_cm, ahora):
        if ahora - self._desde < self.p.espera_quieto_s:
            return 0.0, 0.0
        x, y = self.cubo_ahora(angulo, avanzado_cm)
        visto_despues = self._visto_t > self._visto_t_antes
        if not visto_despues:
            return self._empezar_a_ciegas(angulo, avanzado_cm, ahora,
                                          'no pude verificar con la camara: sigo con la cuenta')
        if abs(y - self.garra.al_costado_cm) <= self.garra.tolerancia_cm:
            return self._empezar_a_ciegas(angulo, avanzado_cm, ahora)
        if self.alineaciones < self.p.max_alineaciones:
            return self._empezar_alinear(angulo, avanzado_cm, ahora)
        return self._empezar_a_ciegas(angulo, avanzado_cm, ahora,
                                      'no quedo alineado con la garra (%.1f cm)' % (
                                          y - self.garra.al_costado_cm))

    def _empezar_a_ciegas(self, angulo, avanzado_cm, ahora, aviso=''):
        if aviso:
            self.avisos.append(aviso)
        self.etapa = A_CIEGAS
        return 0.0, 0.0

    def _a_ciegas(self, visto, angulo, frente, avanzado_cm, ahora):
        x, y = self.cubo_ahora(angulo, avanzado_cm)
        if not visto and frente is not None and not math.isinf(frente):
            esperado = frente_esperado(x, y, self.garra, self.p)
            if abs(frente - esperado) <= self.p.tolerancia_testigo_cm:
                # El frente ve el cilindro: es mas preciso que los encoders
                distancia = frente + self.p.radio_cilindro_cm
                x = self.garra.frente_sensor_cm + math.sqrt(max(0.0, distancia ** 2 - y ** 2))
        falta = x - parada_del_cubo(self.garra, self.p)
        if falta <= 0.5:
            self.etapa = TERMINADO
            return 0.0, 0.0
        if self._lo_perdio(ahora) and falta > self.p.max_a_ciegas_cm:
            return self._empezar_busqueda(angulo, avanzado_cm, ahora)
        return self.p.velocidad_a_ciegas, 0.0

    # --- buscar ------------------------------------------------------------------------

    def _empezar_busqueda(self, angulo, avanzado_cm, ahora):
        self.busquedas += 1
        if self.busquedas > self.p.max_busquedas:
            self.etapa = BLOQUEADO
            self.motivo = 'no encuentro el cubo'
            return 0.0, 0.0
        self.avisos.append('perdi el cubo: lo busco')
        self.etapa = BUSCANDO
        self._paso_busqueda = -1
        return self._siguiente_paso(angulo, avanzado_cm, ahora)

    def _siguiente_paso(self, angulo, avanzado_cm, ahora):
        self._paso_busqueda += 1
        self._desde = ahora
        self._desde_cm = avanzado_cm
        self._giro = None
        if self._paso_busqueda >= len(PASOS_DE_BUSQUEDA):
            self.etapa = BLOQUEADO
            self.motivo = 'no encuentro el cubo'
            return 0.0, 0.0
        paso = PASOS_DE_BUSQUEDA[self._paso_busqueda]
        if paso in (MIRAR_AL_LADO, MIRAR_OTRA_VEZ):
            lado = 1.0 if self._cubo is None or self._cubo[1] >= 0 else -1.0
            self._girar(normalizar_angulo(angulo + lado * self.p.giro_busqueda), ahora)
        elif paso == ENDEREZARSE:
            self._girar(self.cardinal, ahora)
        return 0.0, 0.0

    def _girar(self, objetivo, ahora):
        self._giro = Giro(objetivo, 0, self.pg, ahora, self.ve_si_se_mueve, self.anticipo)

    def _buscando(self, visto, angulo, izquierda, derecha, avanzado_cm, ahora):
        if visto:
            self.etapa = SIGUIENDO          # lo encontro
            self._giro = None
            return 0.0, 0.0
        if self._giro is not None:          # girando para mirar o enderezarse
            orden = self._giro.paso(angulo, avanzado_cm, ahora)
            if not self._giro.termino():
                return orden
            self.anticipo = self._giro.anticipo
            self._giro = None
            self._desde = ahora             # ahora mira quieto
            return 0.0, 0.0
        paso = PASOS_DE_BUSQUEDA[self._paso_busqueda]
        if paso == RETROCEDER:
            pegado = any(c is not None and c < self.p.costado_minimo_cm
                         for c in (izquierda, derecha))
            if pegado or self._desde_cm - avanzado_cm >= self.p.retroceso_busqueda_cm:
                return self._siguiente_paso(angulo, avanzado_cm, ahora)
            return -self.p.velocidad_retroceso, 0.0
        if ahora - self._desde < self.p.espera_quieto_s + self.p.tiempo_sin_ver_s:
            return 0.0, 0.0                 # mira quieto un rato
        return self._siguiente_paso(angulo, avanzado_cm, ahora)
