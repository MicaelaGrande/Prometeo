# Acercarse al cubo (parte 4 del mover nuevo, 2026-12-01). Opcion B, elegida por
# Micaela: acercarse con el cubo CENTRADO y girar una vez, parado, al final.
#
# Solo logica, sin ROS: se prueba sin robot (test/test_acercar.py). Como las otras
# partes: el nodo crea un Acercar y le pasa lo que ve y mide en cada vuelta.
#
#   1. SIGUIENDO: lleva el cubo al centro de la imagen y avanza, cada vez mas lento,
#      hasta que la camara lo ve a distancia_para_alinear (desde el centro del robot).
#      Si el PID del firmware lo corre un poco, no importa: vuelve a apuntar al cubo.
#   2. ALINEANDO: parado y con la IMU, gira EXACTAMENTE giro_garra_grados (7) hacia el
#      lado contrario a la garra, para que la garra lo agarre de costado. Si la camara
#      lo pierde ya cerca (a menos de distancia_para_alinear + max_a_ciegas_cm), frena
#      ahi y gira igual.
#      Mientras gira, el servo de la camara gira lo mismo para el otro lado: la camara
#      sigue mirando al cubo (servo_camara, en grados; 90 = derecho). Queda asi mientras
#      la garra lo agarra; el conductor la vuelve a 90 con el pedido siguiente.
#   3. TERMINADO: sigue la garra (Decision).
#   11/12, pedido de Micaela: SIN tramo a ciegas (avanzaba de mas con las ruedas y
#   chocaba el cubo) y sin calcular el giro: centra y gira 7 grados, ni mas ni menos.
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
    cubo_mas_cercano, normalizar_angulo)

# Etapas
SIGUIENDO = 'siguiendo'
ALINEANDO = 'alineando'
ARRIMANDO_FINAL = 'arrimando_final'  # 12/12: ya de frente al cubo, arrimar_final_cm mas despacio
HASTA_EL_FRENTE = 'hasta_el_frente'  # 12/12: perdio el cubo de cerca: despacio hasta el freno del frente
ARRIMANDO = 'arrimando'             # 11/12: despues del freno del frente, arrimar_cm mas
TIEMPO_MAX_ARRIMAR_S = 3.0
# 12/12 (Micaela): frena lejos, se queda quieto, gira de frente, mide quieto y avanza lo justo
QUIETO_ANTES = 'quieto_antes'       # frena y espera a que las ruedas paren
MIDIENDO = 'midiendo'               # ya de frente y quieto: varias lecturas del frente
LECTURAS_MEDIR = 5
ESPERA_ANTES_DE_MEDIR_S = 0.3
QUIETO_MAX_S = 1.5
AVANCE_FINAL_MAX_CM = 15.0          # tope de seguridad del avance final con las ruedas
FRENTE_CONFIABLE_MIN_CM = 5.0       # 12/12: mas cerca el ultrasonido se traba (repite el ultimo valor)
GIRO_DE_FRENTE_MAX_GRADOS = 15.0   # 12/12: el giro para quedar de frente al cubo, como mucho
SERVO_MAX_GRADOS = 40.0             # 11/12: el servo apunta al cubo hasta +-esto
BUSCANDO = 'buscando'
TERMINADO = 'terminado'
BLOQUEADO = 'bloqueado'

# El giro fijo para la garra (11/12) tiene que quedar dentro de +-esto (grados)
TOLERANCIA_GIRO_GARRA_GRADOS = 1.5
# Servo de la camara (ESP32-CAM): 90 = mirando derecho; mas grados = mas a la izquierda
# (vision.yaml: pan_center_deg 90, pan_sign +1)
SERVO_DERECHO = 90.0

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
    giro_garra_grados: float = 7.0  # 11/12: el giro fijo al final, hacia el lado contrario a la garra
    frente_parar_cubo_cm: float = 5.0  # 11/12: con el frente a esto o menos frena y gira (no lo empuja)
    sin_ver_cerca_s: float = 0.3    # 11/12: de cerca, sin verlo esto ya frena (no espera tiempo_sin_ver_s)
    arrimar_cm: float = 0.0          # 11/12 19:15: despues de ese freno avanza esto despacio
    frente_medir_cubo_cm: float = 0.0   # 12/12: con el frente a esto frena y mide quieto (0 = como antes)
    distancia_final_cubo_cm: float = 1.0  # 12/12: el cubo queda a esto del frente
    giro_max_cerca: float = 0.0          # 12/12: en los ultimos frenar_desde_cm gira como mucho esto (0 = giro_max)
    hasta_el_frente_max_cm: float = 0.0  # 12/12: perdido de cerca, sigue derecho hasta esto (0 = frena ahi)
    arrimar_final_cm: float = 0.0    # 12/12: ya de frente al cubo, avanza esto despacio (0 = no)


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
        self.servo_camara = SERVO_DERECHO  # 11/12: hacia donde tiene que mirar la camara
        self._angulo_al_frenar = None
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
            return self._siguiendo(visto, angulo, avanzado_cm, ahora, frente)
        if self.etapa == QUIETO_ANTES:
            return self._quieto_antes(angulo, avanzado_cm, ahora)
        if self.etapa == MIDIENDO:
            return self._midiendo(frente, avanzado_cm, ahora)
        if self.etapa == HASTA_EL_FRENTE:
            return self._hasta_el_frente(angulo, avanzado_cm, ahora, frente)
        if self.etapa == ARRIMANDO:
            return self._arrimando(angulo, avanzado_cm, ahora)
        if self.etapa == ARRIMANDO_FINAL:
            return self._arrimando_final(avanzado_cm, ahora)
        if self.etapa == ALINEANDO:
            return self._alineando(angulo, avanzado_cm, ahora)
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

    def _siguiendo(self, visto, angulo, avanzado_cm, ahora, frente=None):
        if frente is not None and not math.isinf(frente):
            self._ultimo_frente = frente
        # 11/12 15:26: la camara lo perdio a 24 cm y siguio 1 s empujandolo (frente 7 -> 4).
        # El ultrasonido de adelante si lo ve de cerca: con el frente a frente_parar_cubo_cm
        # frena y gira
        if (self.p.frente_medir_cubo_cm > 0 and self._cubo is not None and frente is not None
                and not math.isinf(frente) and frente <= self.p.frente_medir_cubo_cm):
            self.avisos.append('el frente marca %.0f cm: freno, me pongo de frente y mido quieto'
                               % frente)
            return self._empezar_quieto(avanzado_cm, ahora)
        if (self._cubo is not None and frente is not None and not math.isinf(frente)
                and frente <= self.p.frente_parar_cubo_cm):
            # 11/12 19:15 (Micaela): frena y, muy despacio, avanza arrimar_cm mas con las ruedas
            self.avisos.append('el frente marca %.0f cm: freno y me arrimo %.0f cm despacio'
                               % (frente, self.p.arrimar_cm))
            self.etapa = ARRIMANDO
            self._arrimar_hasta = avanzado_cm + self.p.arrimar_cm
            self._desde = ahora
            return 0.0, 0.0
        if self._cubo is not None and self._visto_t is not None and not visto:
            cubo = self.cubo_ahora(angulo, avanzado_cm)
            if (cubo is not None and ahora - self._visto_t > self.p.sin_ver_cerca_s
                    and math.hypot(*cubo) <= self.p.distancia_para_alinear_cm
                    + self.p.max_a_ciegas_cm):
                return self._perdido_de_cerca(math.hypot(*cubo), angulo, avanzado_cm, ahora)
        if self._lo_perdio(ahora) or self._cubo is None:
            if self._lo_perdio(ahora):
                cubo = self.cubo_ahora(angulo, avanzado_cm)
                cerca = (cubo is not None and math.hypot(*cubo)
                         <= self.p.distancia_para_alinear_cm + self.p.max_a_ciegas_cm)
                if cerca:
                    x, y = cubo
                    # Lo perdio ya cerca (la camara no lo ve de tan cerca): frena y gira
                    return self._perdido_de_cerca(math.hypot(x, y), angulo, avanzado_cm, ahora)
                return self._empezar_busqueda(angulo, avanzado_cm, ahora)
            return 0.0, 0.0
        x, y = self.cubo_ahora(angulo, avanzado_cm)
        distancia = math.hypot(x, y)
        # 11/12 19:50 (Micaela): la camara apunta con el servo hacia donde esta el cubo, para
        # no perderlo de vista. Solo apunta: la distancia sigue siendo la de siempre
        rumbo = math.degrees(math.atan2(y, x))
        self.servo_camara = SERVO_DERECHO + max(-SERVO_MAX_GRADOS, min(SERVO_MAX_GRADOS, rumbo))
        if distancia <= self.p.distancia_para_alinear_cm:
            return self._empezar_alinear(angulo, avanzado_cm, ahora)
        desvio = math.atan2(y, x)
        giro = max(-self.p.giro_max, min(self.p.giro_max, self.p.ganancia_centrar * desvio))
        if abs(desvio) > self.p.angulo_max_avanzando:
            return 0.0, giro
        falta = distancia - self.p.distancia_para_alinear_cm
        avance = self.p.velocidad if falta >= self.p.frenar_desde_cm else max(
            self.p.velocidad_min, self.p.velocidad * falta / self.p.frenar_desde_cm)
        if falta < self.p.frenar_desde_cm and self.p.giro_max_cerca > 0:
            # 12/12 (Micaela): de cerca, girando fuerte (0.3-0.4) con avance 0.03 se trababa
            # (rojo, azul); el verde llego casi derecho. Gira suave y sigue avanzando
            giro = max(-self.p.giro_max_cerca, min(self.p.giro_max_cerca, giro))
        return avance, giro

    def _empezar_quieto(self, avanzado_cm, ahora):
        # 12/12: lo que marcaba el frente al mandar frenar; despues se le resta lo que siguio
        # rodando (rojo 01:53: freno con 7,8, siguio 6,4 y el ultrasonido se trabo en 4,3)
        self._frente_al_frenar = getattr(self, '_ultimo_frente', None)
        self._avanzado_al_frenar = avanzado_cm
        self.etapa = QUIETO_ANTES
        self._quieto_ref = (avanzado_cm, ahora)
        self._desde = ahora
        return 0.0, 0.0

    def _quieto_antes(self, angulo, avanzado_cm, ahora):
        if abs(avanzado_cm - self._quieto_ref[0]) > 0.1:
            self._quieto_ref = (avanzado_cm, ahora)
        if (ahora - self._quieto_ref[1] >= self.p.espera_quieto_s
                or ahora - self._desde >= QUIETO_MAX_S):
            return self._empezar_alinear(angulo, avanzado_cm, ahora)
        return 0.0, 0.0

    def _empezar_medir(self, ahora):
        self.etapa = MIDIENDO
        self._desde = ahora
        self._medidas = []
        return 0.0, 0.0

    def _midiendo(self, frente, avanzado_cm, ahora):
        if ahora - self._desde < ESPERA_ANTES_DE_MEDIR_S:
            return 0.0, 0.0
        if self._frente_al_frenar is not None:
            # 12/12 (Micaela): solo las ruedas. Punto de partida: el ultrasonido al mandar
            # frenar (lejos, mide bien); despues se resta lo que rodo. No se vuelve a medir de
            # cerca (02:10: ruedas 7,2 acerto, ultrasonido quieto 9,8 no)
            ruedas = self._frente_al_frenar - (avanzado_cm - self._avanzado_al_frenar)
            return self._avanzar_hasta_el_final(ruedas, 'ruedas: frente %.1f al frenar - %.1f rodado'
                                                % (self._frente_al_frenar,
                                                   avanzado_cm - self._avanzado_al_frenar),
                                                avanzado_cm, ahora)
        if frente is not None and not math.isinf(frente):
            self._medidas.append(frente)
        if len(self._medidas) < LECTURAS_MEDIR:
            if ahora - self._desde > 2.0:      # sin eco: no avanza a ciegas
                self.avisos.append('no pude medir el frente: me quedo aca')
                self.etapa = TERMINADO
            return 0.0, 0.0
        sensor = mediana(self._medidas)
        # Dos cuentas y la mas chica (nunca cree que esta mas lejos de lo que esta):
        # el ultrasonido quieto (solo si marca 5 cm o mas) y, con las ruedas, lo que marcaba
        # el frente al frenar menos lo que siguio rodando
        ruedas = None
        if self._frente_al_frenar is not None:
            ruedas = self._frente_al_frenar - (avanzado_cm - self._avanzado_al_frenar)
        cuentas = [c for c in (sensor if sensor >= FRENTE_CONFIABLE_MIN_CM else None, ruedas)
                   if c is not None]
        if not cuentas:
            self.avisos.append('el frente marca %.1f (no confiable) y no se cuanto rode: me quedo aca'
                               % sensor)
            self.etapa = TERMINADO
            return 0.0, 0.0
        return self._avanzar_hasta_el_final(min(cuentas), 'ultrasonido quieto %.1f' % sensor,
                                            avanzado_cm, ahora)

    def _avanzar_hasta_el_final(self, medido, como, avanzado_cm, ahora):
        avanzar = min(medido - self.p.distancia_final_cubo_cm, AVANCE_FINAL_MAX_CM)
        self.avisos.append('cubo a %.1f cm (%s): avanzo %.1f cm despacio'
                           % (medido, como, max(avanzar, 0.0)))
        if avanzar < 0.3:
            self.etapa = TERMINADO
            return 0.0, 0.0
        self.etapa = ARRIMANDO_FINAL
        self._arrimar_hasta = avanzado_cm + avanzar
        self._desde = ahora
        self._tiempo_arrimar = max(TIEMPO_MAX_ARRIMAR_S, 2.0 * avanzar / (100.0 * self.p.velocidad_a_ciegas))
        return 0.0, 0.0

    def _perdido_de_cerca(self, distancia, angulo, avanzado_cm, ahora):
        # 12/12 (Micaela): el verde (freno por el frente a 3 cm + arrimado) quedaba justo; el
        # rojo y el azul, perdidos de cerca por la camara, 1 cm lejos. Ahora sigue derecho
        # despacio hasta que el frente marque frente_parar_cubo_cm (tope hasta_el_frente_max_cm)
        if self.p.frente_medir_cubo_cm > 0:
            self.avisos.append('perdi el cubo de cerca (a %.0f cm): freno, me pongo de frente y '
                               'mido quieto' % distancia)
            return self._empezar_quieto(avanzado_cm, ahora)
        if self.p.hasta_el_frente_max_cm <= 0:
            self.avisos.append('perdi el cubo de cerca (a %.0f cm): freno y giro para la garra'
                               % distancia)
            return self._empezar_alinear(angulo, avanzado_cm, ahora)
        self.avisos.append('perdi el cubo de cerca (a %.0f cm): sigo despacio hasta que el frente '
                           'marque %.0f cm' % (distancia, self.p.frente_parar_cubo_cm))
        self.etapa = HASTA_EL_FRENTE
        self._hasta_el_frente_tope = avanzado_cm + self.p.hasta_el_frente_max_cm
        self._desde = ahora
        return 0.0, 0.0

    def _hasta_el_frente(self, angulo, avanzado_cm, ahora, frente):
        if frente is not None and not math.isinf(frente) and frente <= self.p.frente_parar_cubo_cm:
            self.avisos.append('el frente marca %.0f cm: freno y me arrimo %.1f cm despacio'
                               % (frente, self.p.arrimar_cm))
            self.etapa = ARRIMANDO
            self._arrimar_hasta = avanzado_cm + self.p.arrimar_cm
            self._desde = ahora
            return 0.0, 0.0
        if avanzado_cm >= self._hasta_el_frente_tope or ahora - self._desde > TIEMPO_MAX_ARRIMAR_S:
            self.avisos.append('llegue al tope sin que el frente marque %.0f cm: freno y giro'
                               % self.p.frente_parar_cubo_cm)
            return self._empezar_alinear(angulo, avanzado_cm, ahora)
        return self.p.velocidad_a_ciegas, 0.0

    def _empezar_arrimado_final(self, avanzado_cm, ahora):
        # 12/12 (Micaela): el giro para quedar de frente lo corre (casi siempre hacia atras).
        # Avanza despacio SOLO lo que las ruedas dicen que retrocedio en el giro (tope de
        # seguridad arrimar_final_cm). Si fue para adelante o no se movio, no avanza nada.
        atras = self._avanzado_antes_del_giro - avanzado_cm
        avanzar = min(atras, self.p.arrimar_final_cm)
        if avanzar < 0.3:
            self.etapa = TERMINADO
            return 0.0, 0.0
        self.avisos.append('el giro me corrio %.1f cm atras: avanzo %.1f cm despacio' % (atras, avanzar))
        self.etapa = ARRIMANDO_FINAL
        self._arrimar_hasta = avanzado_cm + avanzar
        self._desde = ahora
        return 0.0, 0.0

    def _arrimando_final(self, avanzado_cm, ahora):
        # con las ruedas; si no avanzan (toco el cubo) termina igual
        tope = getattr(self, '_tiempo_arrimar', TIEMPO_MAX_ARRIMAR_S)
        if avanzado_cm >= self._arrimar_hasta or ahora - self._desde > tope:
            self.etapa = TERMINADO
            return 0.0, 0.0
        return self.p.velocidad_a_ciegas, 0.0

    def _arrimando(self, angulo, avanzado_cm, ahora):
        # Con las ruedas, sin mirar el ultrasonido (de tan cerca no mide). Si las ruedas no
        # avanzan en TIEMPO_MAX_ARRIMAR_S (toco el cubo), gira igual
        if avanzado_cm >= self._arrimar_hasta or ahora - self._desde > TIEMPO_MAX_ARRIMAR_S:
            return self._empezar_alinear(angulo, avanzado_cm, ahora)
        return self.p.velocidad_a_ciegas, 0.0

    def _empezar_alinear(self, angulo, avanzado_cm, ahora):
        if abs(self.p.giro_garra_grados) < 0.5:
            # 11/12 23:30 (Micaela): sin el giro fijo de 7 grados, el auto gira hasta quedar
            # DE FRENTE al cubo (el servo lo seguia, pero el chasis quedaba torcido)
            cubo = self.cubo_ahora(angulo, avanzado_cm)
            giro = math.atan2(cubo[1], cubo[0]) if cubo is not None else 0.0
            # 12/12: de cerca la camara mide mal (verde: pidio 37 y dejo la garra de costado)
            tope = math.radians(GIRO_DE_FRENTE_MAX_GRADOS)
            giro = max(-tope, min(tope, giro))
            if abs(giro) < math.radians(TOLERANCIA_GIRO_GARRA_GRADOS):
                self.alineaciones += 1
                self.servo_camara = SERVO_DERECHO
                if self.p.frente_medir_cubo_cm > 0:
                    return self._empezar_medir(ahora)
                self.etapa = TERMINADO     # no giro: no se corrio, no avanza nada
                return 0.0, 0.0
            self.avisos.append('me pongo de frente al cubo: giro %.0f grados' % math.degrees(giro))
            self._de_frente = giro
        else:
            self._de_frente = None
            # Giro fijo: la garra esta a la izquierda (al_costado_cm > 0), asi que gira a la
            # derecha para que el cubo quede de ese lado.
            giro = math.radians(self.p.giro_garra_grados)
            if self.garra.al_costado_cm > 0:
                giro = -giro
        self.alineaciones += 1
        self._angulo_al_frenar = angulo
        self._avanzado_antes_del_giro = avanzado_cm   # despues: el punto mas adelantado del giro
        # Con la tolerancia comun (5 grados) un giro de 7 frenaria a los 2: este es chico
        # y tiene que ser justo
        pg = replace(self.pg, tolerancia=math.radians(TOLERANCIA_GIRO_GARRA_GRADOS),
                     tolerancia_aceptable=math.radians(2 * TOLERANCIA_GIRO_GARRA_GRADOS))
        self._giro = Giro(normalizar_angulo(angulo + giro), 0, pg, ahora,
                          self.ve_si_se_mueve, self.anticipo)
        self.etapa = ALINEANDO
        return 0.0, 0.0

    def _alineando(self, angulo, avanzado_cm, ahora):
        # 12/12: rojo: al empezar a girar siguio 5 cm de inercia y despues retrocedio 2; contra
        # el comienzo daba "avanzo". Se compara contra el punto mas adelantado
        self._avanzado_antes_del_giro = max(self._avanzado_antes_del_giro, avanzado_cm)
        # La camara gira lo mismo que el chasis, para el otro lado: sigue viendo el cubo
        girado = math.degrees(normalizar_angulo(angulo - self._angulo_al_frenar))
        if getattr(self, '_de_frente', None) is not None:
            # de frente al cubo: la camara apunta a lo que falta girar (al final, derecha)
            falta = math.degrees(self._de_frente) - girado
            self.servo_camara = max(0.0, min(180.0, SERVO_DERECHO + falta))
        else:
            self.servo_camara = max(0.0, min(180.0, SERVO_DERECHO - girado))
        orden = self._giro.paso(angulo, avanzado_cm, ahora)
        if not self._giro.termino():
            return orden
        self.anticipo = self._giro.anticipo
        if self._giro.aviso or self._giro.motivo:
            self.avisos.append('girando para la garra: ' + (self._giro.aviso or self._giro.motivo))
        self._giro = None
        if getattr(self, '_de_frente', None) is not None:
            self.servo_camara = SERVO_DERECHO
            if self.p.frente_medir_cubo_cm > 0:
                return self._empezar_medir(ahora)
            return self._empezar_arrimado_final(avanzado_cm, ahora)
        self.etapa = TERMINADO
        return 0.0, 0.0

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
