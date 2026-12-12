# El "cerebro" del mover (parte 5a del mover nuevo, 2026-12-01).
#
# Solo logica, sin ROS: se prueba sin robot (test/test_conductor.py). El nodo
# mover.py le pasa todo lo que llega (sensores, lugares, pedidos, la llave) y
# publica lo que el conductor deja en 'salidas'. El conductor decide que pieza usar:
#
#   (no AUTO) QUIETO --llave en AUTO--> AVANZANDO --llega un lugar--> ESPERANDO
#   Pedidos (de Decision o Exploracion, por la accion /mover):
#     IR_A_SALIDA izquierda/derecha: Acomodar -> Giro -> TERMINADA -> AVANZANDO
#     IR_A_SALIDA adelante:          se endereza (Giro) -> TERMINADA -> AVANZANDO
#     VUELTA:                        Acomodar -> Giro de 180 hacia el costado con mas
#                                    lugar -> TERMINADA -> AVANZANDO
#     ACERCARSE:                     guarda el cardinal -> Acercar -> TERMINADA (quieto)
#     ACERCARSE_BANDEJA (11/12):     guarda el cardinal -> AcercarBandeja (se pega al centro)
#                                    -> TERMINADA (quieto). La VUELTA siguiente retrocede
#                                    retroceso_bandeja_cm antes de enderezarse y girar.
#   Un pedido nuevo mientras trabaja: cancela lo que hacia (CANCELADA) y atiende el
#   nuevo (decidido 01/12: Decision tiene la ultima palabra).
#
# Lo aprendido vive aca y lo comparten todas las piezas: el ancho del pasillo, la
# inercia del giro, el cardinal guardado antes del cubo y la posicion de laberinto.
# El angulo: IMU si esta LISTA; si no, encoders; si no, el tiempo (y avisa).
# Distancias en cm (la posicion en metros, como /odom), angulos en rad.

import math
import traceback
from dataclasses import dataclass, replace

from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar

from prometeo_navigation.acercar import TERMINADO as ACERCO, Acercar, parada_del_cubo
from prometeo_navigation.acomodar import (
    IZQUIERDA as PUERTA_IZQUIERDA, DERECHA as PUERTA_DERECHA, Acomodar,
    costado_necesario, frente_minimo_para_girar, objetivo_esquina, objetivo_puerta)
from prometeo_navigation.bandeja import TERMINADO as EN_LA_BANDEJA, AcercarBandeja
from prometeo_navigation.avanzar import CALLEJON, MIRAR_ALREDEDOR, AnchoAprendido, Avanzar
from prometeo_navigation.giro import (
    FUENTE_ENCODERS, FUENTE_IMU, TERMINADO as GIRO, Giro, VigiaImu, elegir_fuente,
    puede_ver_si_se_mueve)
from prometeo_navigation.maniobras import (
    PosicionLaberinto, angulo_por_encoders, cardinal_mas_cercano, es_puerta,
    giro_de_salida, normalizar_angulo, rumbo_objetivo)

# Etapas del conductor
QUIETO = 'quieto'
AVANZANDO = 'avanzando'
ESPERANDO = 'esperando'
ACOMODANDO = 'acomodando'
GIRANDO = 'girando'
ACERCANDO = 'acercando'
ACERCANDO_BANDEJA = 'acercando_bandeja'
RETIRANDOSE = 'retirandose'    # despues del cubo: se aleja del cilindro antes de girar

# Lo que deja en 'salidas' para que el nodo lo publique: (TIPO, dato)
RESULTADO = 'resultado'                  # dato: (id del pedido, Mover.Result.X)
REINICIAR_DETECTOR = 'reiniciar_detector'
PEDIR_MIRAR = 'mirar_alrededor'
SALIDA_TOMADA = 'salida_tomada'          # dato: la salida
AVISAR_CALLEJON = 'callejon'             # dato: (x, y, orientacion) de la libreta
AVISO = 'aviso'                          # dato: texto para el panel
SERVO_CAMARA = 'servo_camara'            # dato: grados del servo de la camara (90 = derecho)

# Por que esta pausado el conductor
PAUSA_CONEXION = 'conexion'
PAUSA_IMU = 'imu'

# Media vuelta: va por la izquierda salvo que la derecha tenga mas que esto de lugar extra
MARGEN_VUELTA_DERECHA_CM = 5.0


@dataclass
class Entrada:
    """Lo que midio el robot en esta vuelta del reloj (el nodo lo arma)."""
    izquierda: float          # cm; inf = sin eco; None = sin dato
    derecha: float
    frente: float
    imu_grados: float         # None si no hay
    imu_lista: bool
    ruedas: tuple             # (izquierda, derecha) m/s de los encoders, o None si no llegan
    detecciones: list         # lo nuevo de vision (o None)
    ahora: float              # s
    dt: float                 # s desde la vuelta anterior
    frenado: bool = False     # la placa avisa que freno los motores (estado_motores)
    desconectada: bool = False  # no llega nada de la ESP32 (conexion.py): pausa la maniobra


# 11/12: si F0 - F1 (lo que cambio el frente mientras pasaba la puerta) difiere del ancho
# medido con las ruedas en mas que esto, el frente vio otra cosa y no se usa (cm)
DIFERENCIA_FRENTE_RUEDAS_CM = 15.0


def frente_no_coincide(lugar):
    """True si F0/F1 y el ancho de la puerta medido con las ruedas no coinciden."""
    ancho = getattr(lugar, 'ancho_puerta', -1.0)
    if ancho <= 0 or lugar.frente_inicial < 0 or lugar.frente_final < 0:
        return False
    return abs((lugar.frente_inicial - lugar.frente_final) - ancho) > DIFERENCIA_FRENTE_RUEDAS_CM


class Conductor:

    def __init__(self, geo, giro, acomodo, avance, acercar, garra,
                 separacion_efectiva_cm, desvio_max_cardinal, reintentos_giro=2,
                 espera_imu_s=0.0, anticipo_inicial=0.0, imu_congelada_s=0.0,
                 imu_congelada_ruedas=0.0, espera_mirar_s=0.0, bandeja=None,
                 retroceso_bandeja_cm=5.0):
        self.geo = geo
        self.pg = giro
        self.pa = acomodo
        self.pv = avance
        self.pc = acercar
        self.pb = bandeja                          # ParametrosBandeja (None: no se usa)
        self.retroceso_bandeja_cm = retroceso_bandeja_cm
        self.desde_la_bandeja = False              # la proxima VUELTA retrocede eso primero
        self.servo_camara = 90.0                   # lo ultimo que se mando al servo de la camara
        # 11/12: volviendo, mapeo avisa (/navegacion/rapido_cm) cuantos cm del tramo
        # siguiente puede ir a velocidad_vuelta: los metros conocidos del tramo menos un
        # margen. Despues vuelve a la normal, ANTES de llegar al lugar. 0 = normal
        self.rapido_cm = 0.0
        self.velocidad_vuelta = None
        self._rapido_hasta_cm = 0.0
        self.garra = garra
        self.separacion = separacion_efectiva_cm
        self.desvio_max = desvio_max_cardinal
        self.reintentos_giro = reintentos_giro   # giro BLOQUEADO: reintentos antes de rendirse
        # IMU congelada (08/12): ruedas girando y la IMU sin valores nuevos (giro.py)
        self.vigia_imu = VigiaImu(imu_congelada_s, imu_congelada_ruedas, separacion_efectiva_cm)
        # Freno por pared cerca y nadie aviso un lugar (08/12): espera esto y sigue
        # avanzando sin ese freno en el tramo. 0 = espera para siempre (como antes)
        self.espera_mirar_s = espera_mirar_s
        self._mirando_desde = None     # hora en que freno por pared cerca (None = no)
        # Red de seguridad (paso_seguro): errores seguidos y cuando fue el ultimo
        self.calma_errores_s = 2.0
        self._errores = 0
        self._ultimo_error = None
        # Lo aprendido (dura toda la partida)
        self.posicion = PosicionLaberinto()
        self.ancho = AnchoAprendido(avance.lecturas_ancho, avance.variacion_ancho_cm, geo,
                                    avance.costado_max_pasillo_cm, avance.salto_ancho_cm)
        # Cuanto sigue girando al frenar (rad). Arranca con lo medido en el robot real y
        # despues lo corrige cada giro (giro.py). Antes arrancaba en 0: el primer giro de
        # cada largada se pasaba ~25 grados (04/12)
        self.anticipo = anticipo_inicial
        self.giro_por_empujon = 0.0    # rad que gira el empujon mas chico (giro.py)
        self.cardinal_guardado = None
        # El cardinal desde donde se cuenta el giro del pedido actual: se fija al llegar el
        # pedido. Si se recalculara a mitad de un giro (por ejemplo al reintentar), con el
        # robot a 50 grados el cardinal mas cercano ya es otro y giraria de mas.
        self._base_pedido = None
        self._reintentos = 0           # reintentos del giro del pedido actual
        # Estado
        self.etapa = QUIETO
        self.salidas = []
        self.angulo = 0.0              # rad; con IMU es la IMU, si no, estimado
        self.fuente = None
        self._fuente_anterior = None
        self._fuente_avisada = FUENTE_IMU
        self.lugar = None              # el ultimo lugar que aviso el detector
        self.pedido = None             # (id, accion, salida, color)
        self._pieza = None
        self._despues = None
        self._avanzado_cm = 0.0        # total, para las piezas
        self._orden = (0.0, 0.0)
        self._lecturas = (None, None, None)
        self._con_encoders = False     # llegan encoders? (sin ellos, distancia = tiempo x vel)
        # Pausa por desconexion: la maniobra queda congelada y su cronometro no corre.
        # La hora que reciben las piezas es la real menos todo el tiempo pausado.
        self._pausado = False
        self._pausa_desde = None       # hora real en que empezo la pausa
        self._pausa_avisada = False    # aviso al panel (no en QUIETO: en manual no importa)
        self._pausado_s = 0.0          # segundos pausados en total
        self._pausa_motivo = None      # CONEXION o IMU: que aviso dar al volver
        # Espera a la IMU (robot real 03/12 18:33: la ESP32 se reinicio, la IMU quedo
        # calibrando y, como el mover seguia girando, NUNCA termino). Para calibrar el
        # firmware necesita los motores en 0 unos 2.2 s seguidos (imu.c). Si la IMU ya
        # estuvo LISTA y deja de estarlo, pausa como en una desconexion, hasta espera_imu_s.
        self.espera_imu_s = espera_imu_s
        self._imu_vista_lista = False  # estuvo LISTA alguna vez (si nunca, no hay que esperar)
        self._imu_perdida_desde = None  # hora real en que dejo de estar LISTA
        self._imu_espera_vencida = False

    # --- lo que llama el nodo -------------------------------------------------

    def cambio_de_modo(self, auto, terminado):
        if terminado:
            self._cancelar_pedido()
            self.etapa = QUIETO
            self._pieza = None
        elif auto and self.etapa == QUIETO:
            self._empezar_a_avanzar()

    def llego_un_lugar(self, lugar):
        """El detector aviso un lugar: frena y espera el pedido."""
        self.lugar = lugar
        self._mirando_desde = None                  # alguien aviso: ya no espera
        if self.etapa == AVANZANDO:
            self.etapa = ESPERANDO
            self._pieza = None

    def nuevo_pedido(self, id_pedido, accion, salida, color):
        """Devuelve False si no puede atenderlo (no esta en AUTO)."""
        if self.etapa == QUIETO:
            return False
        self._cancelar_pedido()                     # lo que hacia queda CANCELADO
        self._mirando_desde = None
        self._mandar_servo(90.0)                    # la camara vuelve a mirar derecho
        self.pedido = (id_pedido, accion, salida, color)
        self._reintentos = 0
        self._base_pedido = None
        self._base_pedido = self._base()            # fijo para todo el pedido
        self._atender(accion, salida)
        return True

    def _atender(self, accion, salida):
        """Empieza la maniobra del pedido desde donde esta el robot."""
        if accion == Mover.Goal.ACERCARSE:
            self._empezar_acercarse()
        elif accion == Mover.Goal.ACERCARSE_BANDEJA and self.pb is not None:
            self._empezar_bandeja()
        elif salida == Lugar.ADELANTE:
            self._girar(self._base(), Lugar.ADELANTE)
        elif salida in (Lugar.IZQUIERDA, Lugar.DERECHA, Mover.Goal.VUELTA):
            self._empezar_acomodo(salida)
        else:
            self._terminar(Mover.Result.BLOQUEADA, 'pedido raro: %s %s' % (accion, salida))

    # --- red de seguridad -------------------------------------------------------

    def paso_seguro(self, e):
        """Como paso(), pero un error del codigo no tira abajo al mover (en la compe no
        hay Reiniciar). Escalera, que vuelve a empezar despues de calma_errores_s sin
        errores:
        1) rehace la maniobra desde donde esta (mismo objetivo: el giro sigue al mismo
           rumbo, el pedido con la misma direccion de base);
        2) contesta BLOQUEADA y pide mirar alrededor (Decision / Mapeo eligen de nuevo);
        3) frena y avisa; sigue probando en cada vuelta.
        Devuelve (avance, giro, error): error es el texto si hubo uno, si no None."""
        try:
            orden = self.paso(e)
        except Exception as error:    # noqa: BLE001 -- justamente: cualquier error
            detalle = traceback.format_exc()
            return 0.0, 0.0, self._rescatar(e, error) + '\n' + detalle
        if (self._ultimo_error is not None
                and e.ahora - self._ultimo_error > self.calma_errores_s):
            self._errores = 0
            self._ultimo_error = None
        return orden[0], orden[1], None

    def _rescatar(self, e, error):
        texto = '%s: %s' % (type(error).__name__, error)
        self._errores += 1
        self._ultimo_error = e.ahora
        self._orden = (0.0, 0.0)
        try:
            if self._errores == 1:
                self.salidas.append((AVISO, 'error en %s (%s): rehago la maniobra desde '
                                     'donde estoy' % (self.etapa, texto)))
                self._rehacer()
            elif self._errores == 2:
                self.salidas.append((AVISO, 'error otra vez (%s): pido mirar alrededor'
                                     % texto))
                self._terminar(Mover.Result.BLOQUEADA)
                self.salidas.append((PEDIR_MIRAR, None))
            elif self._errores == 3:
                self.salidas.append((AVISO, 'error otra vez (%s): freno y espero' % texto))
                self._pieza = None
                if self.etapa != QUIETO:
                    self.etapa = ESPERANDO
        except Exception as otro:     # noqa: BLE001 -- el rescate tampoco puede caerse
            self._pieza = None
            if self.etapa != QUIETO:
                self.etapa = ESPERANDO
            texto += ' / al rescatar: %s: %s' % (type(otro).__name__, otro)
        return texto

    def _rehacer(self):
        """Empieza de nuevo la maniobra actual desde donde esta el robot."""
        self._pieza_inicio = None
        if self.etapa == AVANZANDO:
            self._empezar_a_avanzar()
        elif self.etapa == GIRANDO and isinstance(self._pieza, Giro):
            giro = self._pieza
            self._pieza = Giro(giro.objetivo, giro.sentido, self.pg, 0.0,
                               self._ve_si_se_mueve(), self.anticipo, self.giro_por_empujon)
        elif self.pedido is not None:
            self._atender(self.pedido[1], self.pedido[2])
        elif self.etapa not in (QUIETO, ESPERANDO):
            self._pieza = None
            self.etapa = ESPERANDO

    def estado(self):
        """Resumen para el panel (navegacion/estado_mover): que hace, en que paso
        esta la pieza que trabaja y de donde saca el angulo. No cambia nada."""
        paso = getattr(self._pieza, 'etapa', None)   # 'retiro' es texto, no tiene etapa
        return {'etapa': self.etapa, 'paso': paso, 'angulo_con': self.fuente,
                'ancho': self.ancho.valor,
                'objetivo_frente': getattr(self._pieza, 'objetivo_frente', None)}

    def cancelar(self, id_pedido):
        if self.pedido and self.pedido[0] == id_pedido:
            self._cancelar_pedido()
            self.etapa = ESPERANDO
            self._pieza = None

    def poner_posicion(self, x, y, orientacion):
        self.posicion.poner(x, y, orientacion)

    def paso(self, e):
        """(avance m/s, giro rad/s) para esta vuelta del reloj."""
        if e.desconectada:
            return self._pausar(e, PAUSA_CONEXION)
        e = self._vigilar_imu(e)
        if self._esperar_imu(e):
            return self._pausar(e, PAUSA_IMU)
        if self._pausado:
            self._pausado = False
            if self._pausa_avisada:
                que = ('volvio la conexion' if self._pausa_motivo == PAUSA_CONEXION
                       else 'la IMU quedo lista')
                self.salidas.append((AVISO, '%s (%.1f s): sigo %s' % (
                    que, e.ahora - self._pausa_desde, self.etapa)))
        e = replace(e, ahora=e.ahora - self._pausado_s)   # la hora sin las pausas
        self._lecturas = (e.frente, e.izquierda, e.derecha)
        self._con_encoders = e.ruedas is not None
        self._medir_angulo(e)
        delta = self._medir_avance(e)
        if (self.etapa == ESPERANDO and self._mirando_desde is not None
                and e.ahora - self._mirando_desde >= self.espera_mirar_s > 0):
            # 08/12 16:35: freno por un eco falso, el detector vio un pasillo y no aviso
            # nada; el mover quedo esperando 34 s. Sigue, sin el freno de pared cerca.
            self._mirando_desde = None
            self.salidas.append((AVISO, 'nadie aviso un lugar en %.0f s: sigo avanzando '
                                 '(sin el freno de pared cerca en este tramo)' % self.espera_mirar_s))
            self._empezar_a_avanzar(nuevo_pasillo=False)
            self._pieza.usar_freno_cerca = False
        if self.etapa in (QUIETO, ESPERANDO) or self._pieza is None:
            self._orden = (0.0, 0.0)
            return self._orden
        self._avanzado_cm += delta
        if self.etapa == AVANZANDO:
            orden = self._avanzando(e)
        else:
            orden = self._pieza_paso(e)
            if self.etapa != AVANZANDO:
                self.posicion.avanzar(delta / 100)
        self._orden = orden
        return orden

    def _vigilar_imu(self, e):
        """IMU congelada: cuenta como no lista (el conductor frena y espera, y si no
        vuelve sigue con encoders, como con una IMU PERDIDA). Avisa una vez."""
        estaba = self.vigia_imu.congelada
        estimado = self.vigia_imu.angulo_estimado()
        congelada = self.vigia_imu.paso(e.imu_grados, e.ruedas, e.dt, e.ahora)
        if congelada and not estaba and self.etapa != QUIETO:
            self.salidas.append((AVISO, 'IMU congelada: las ruedas giran y no llega angulo '
                                 'nuevo hace %.1f s: freno' % self.vigia_imu.segundos))
        elif estaba and not congelada and self.etapa != QUIETO:
            # Lo que giro mientras estuvo cortada puede no estar en su angulo
            diferencia = math.degrees(normalizar_angulo(
                math.radians(e.imu_grados) - estimado))
            self.salidas.append((AVISO, 'la IMU volvio a mandar angulo (difiere %.0f grados '
                                 'de los encoders)' % diferencia))
        if congelada:
            return replace(e, imu_lista=False, imu_grados=None)
        return e

    def _esperar_imu(self, e):
        """True si hay que quedarse quieto para que la IMU termine de calibrar."""
        if e.imu_lista:
            self._imu_vista_lista = True
            self._imu_perdida_desde = None
            self._imu_espera_vencida = False
            return False
        if not self._imu_vista_lista or self.etapa == QUIETO or self._imu_espera_vencida:
            return False
        if self._imu_perdida_desde is None:
            self._imu_perdida_desde = e.ahora
        if e.ahora - self._imu_perdida_desde < self.espera_imu_s:
            return True
        self._imu_espera_vencida = True     # no vuelve: sigue sin IMU (encoders)
        self.salidas.append((AVISO, 'la IMU no quedo lista en %.0f s: sigo sin IMU'
                             % self.espera_imu_s))
        return False

    def _pausar(self, e, motivo):
        """Frena y congela la maniobra: sin conexion con la ESP32 (frena sola) o
        esperando que la IMU calibre. No mide nada (ni estima el giro o el avance por
        tiempo: el robot esta quieto) y no le pasa la vuelta a la pieza. Al volver
        sigue donde estaba."""
        if not self._pausado or motivo != self._pausa_motivo:
            if not self._pausado:
                self._pausa_desde = e.ahora
            self._pausado = True
            self._pausa_motivo = motivo
            self._pausa_avisada = self.etapa != QUIETO
            if self._pausa_avisada:
                texto = ('sin conexion con la ESP32' if motivo == PAUSA_CONEXION else
                         'la IMU no manda angulo: espero quieto' if self.vigia_imu.congelada
                         else 'la IMU se esta calibrando (se reinicio la ESP32?): espero quieto')
                self.salidas.append((AVISO, '%s: pauso %s' % (texto, self.etapa)))
        self._pausado_s += e.dt                 # el cronometro de la maniobra no corre
        self._orden = (0.0, 0.0)
        return self._orden

    # --- medir --------------------------------------------------------------------

    def _medir_angulo(self, e):
        encoders = e.ruedas is not None
        fuente = elegir_fuente(e.imu_lista and e.imu_grados is not None, encoders)
        self._fuente_anterior, self.fuente = self.fuente, fuente
        # Avisa una vez cada vez que cambia, y solo si ya esta andando (al arrancar la
        # IMU todavia se esta calibrando)
        if self.etapa != QUIETO and fuente != self._fuente_avisada:
            if fuente != FUENTE_IMU:
                self.salidas.append((AVISO, 'giro sin IMU: uso %s' % fuente))
            self._fuente_avisada = fuente
        estimado = self.vigia_imu.angulo_estimado()
        if fuente == FUENTE_IMU:
            self.angulo = normalizar_angulo(math.radians(e.imu_grados))
        elif self._fuente_anterior == FUENTE_IMU and estimado is not None:
            # Recien se perdio la IMU: arranca del ultimo angulo de la IMU + lo que
            # giraron las ruedas desde entonces (08/12: si no, se pierde lo girado
            # mientras llegaba el valor viejo)
            self.angulo = estimado
        elif fuente == FUENTE_ENCODERS:
            izq, der = (v * e.dt * 100 for v in e.ruedas)
            self.angulo = normalizar_angulo(
                self.angulo + angulo_por_encoders(izq, der, self.separacion))
        else:
            self.angulo = normalizar_angulo(self.angulo + self._orden[1] * e.dt)

    def _medir_avance(self, e):
        if e.ruedas is not None:
            return (e.ruedas[0] + e.ruedas[1]) / 2 * e.dt * 100
        return self._orden[0] * e.dt * 100

    def _ve_si_se_mueve(self):
        return puede_ver_si_se_mueve(self.fuente)

    # --- avanzar ------------------------------------------------------------------

    def _empezar_a_avanzar(self, nuevo_pasillo=True):
        if nuevo_pasillo:
            self.ancho.nuevo_pasillo()
        objetivo = costado_necesario(self.pa, self.geo)
        if self.ancho.valor is not None:
            objetivo = max(objetivo, self.ancho.valor / 2 - self.geo.costado_al_costado)
        pv = self.pv
        self._rapido_hasta_cm = 0.0
        if (self.rapido_cm > 0 and self.velocidad_vuelta
                and self.velocidad_vuelta > self.pv.velocidad):
            pv = replace(self.pv, velocidad=self.velocidad_vuelta)
            self._rapido_hasta_cm = self.rapido_cm
            self.rapido_cm = 0.0                   # una vez por tramo
        self._pieza = Avanzar(pv, self.geo, self.pa, self.pg, self.ancho, self._base(),
                              objetivo, 0.0, self._ve_si_se_mueve())
        self.etapa = AVANZANDO

    def _avanzando(self, e):
        antes = self._pieza.avanzado_cm
        encoders_cm = self._medir_avance(e) if e.ruedas is not None else None
        rumbo_imu = self.angulo if self.fuente == FUENTE_IMU else None   # sin IMU no corrige
        orden = self._pieza.paso(self.angulo, e.frente, e.izquierda, e.derecha,
                                 encoders_cm, e.ahora, e.dt, e.frenado, rumbo_imu=rumbo_imu)
        self.posicion.avanzar((self._pieza.avanzado_cm - antes) / 100)
        if self._rapido_hasta_cm and self._pieza.avanzado_cm >= self._rapido_hasta_cm:
            self._rapido_hasta_cm = 0.0
            self._pieza.p = self.pv                 # cerca del lugar: velocidad normal
            self._pieza.avisos.append('cerca del lugar siguiente: velocidad normal')
        self._pasar_avisos(self._pieza.avisos)
        if self._pieza.freno_por_cerca:
            self._mirando_desde = e.ahora           # si nadie avisa, sigue (paso)
        for evento in self._pieza.eventos:
            if evento == MIRAR_ALREDEDOR:
                self.salidas.append((PEDIR_MIRAR, None))
            elif evento == CALLEJON:
                self.salidas.append((AVISAR_CALLEJON, (
                    self.posicion.x, self.posicion.y, self.posicion.orientacion())))
            self.etapa = ESPERANDO
            self._pieza = None
        if self._pieza is not None:
            self._pieza.eventos.clear()
        return orden if self.etapa == AVANZANDO else (0.0, 0.0)

    # --- pedidos --------------------------------------------------------------------

    def _base(self):
        """Desde donde se cuenta el giro: el cardinal guardado antes del cubo, o el
        cardinal mas cercano a donde mira."""
        if self.cardinal_guardado is not None:
            return self.cardinal_guardado
        if self._base_pedido is not None:
            return self._base_pedido
        return cardinal_mas_cercano(self.angulo)

    def _retiro_del_cilindro(self):
        """Cuanto retroceder despues del cubo para girar sin tocar el cilindro (cm)."""
        hasta_el_cilindro = math.hypot(parada_del_cubo(self.garra, self.pc),
                                       self.garra.al_costado_cm)
        necesario = (self.pa.radio_giro_cm + self.pa.margen_giro_cm
                     + self.pc.radio_cilindro_cm + self.pc.margen_cilindro_cm)
        return max(0.0, necesario - hasta_el_cilindro)

    def _empezar_acomodo(self, salida):
        if self.cardinal_guardado is not None:
            # Viene del cubo: el frente puede estar viendo el cilindro (no una pared).
            # Primero se aleja del cilindro y despues solo se endereza y verifica.
            self._salida = salida
            self._retirar_cm = (self.retroceso_bandeja_cm if self.desde_la_bandeja
                                else self._retiro_del_cilindro())
            self.desde_la_bandeja = False
            self._pieza = 'retiro'
            self._pieza_inicio = None
            self.etapa = RETIRANDOSE
            return
        frente, izquierda, derecha = self._lecturas
        kw = {}
        if salida == Mover.Goal.VUELTA or not es_puerta(self.lugar):
            if frente is not None and not math.isinf(frente):
                kw['objetivo_frente'] = objetivo_esquina(self.ancho.valor, self.pa, self.geo)
        else:
            objetivo = objetivo_puerta(self.lugar.frente_inicial, self.lugar.frente_final,
                                       self.geo)
            ancho_ruedas = getattr(self.lugar, 'ancho_puerta', -1.0)
            if objetivo is not None and frente_no_coincide(self.lugar):
                # 11/12 (el 9, dos veces): el frente vio la esquina de la isla y doblo 40 cm
                # pasado. Si F0 - F1 no da el ancho que midieron las ruedas, no usa el frente
                self._pasar_avisos([
                    'el frente no coincide con las ruedas (F0-F1 %.0f, puerta %.0f cm): busco '
                    'el medio con el costado' % (self.lugar.frente_inicial
                                                 - self.lugar.frente_final, ancho_ruedas)])
                objetivo = None
            if objetivo is not None:
                kw['objetivo_frente'] = objetivo
            else:
                kw['lado_puerta'] = (PUERTA_IZQUIERDA if salida == Lugar.IZQUIERDA
                                     else PUERTA_DERECHA)
                kw['ancho'] = ancho_ruedas if ancho_ruedas > 0 else self.ancho.valor
        # 11/12: al girar 90 grados el robot se corre (izquierda hacia atras, derecha hacia
        # adelante): para antes/despues por eso, asi queda centrado despues del giro
        corre = (self.pa.corre_giro_izq_cm if salida == Lugar.IZQUIERDA else
                 self.pa.corre_giro_der_cm if salida == Lugar.DERECHA else 0.0)
        if corre:
            if 'objetivo_frente' in kw:
                antes = kw['objetivo_frente']   # nunca mas cerca de lo que deja girar
                kw['objetivo_frente'] = max(antes + corre,
                                            min(antes, frente_minimo_para_girar(self.pa, self.geo)))
            else:
                kw['adelanto_cm'] = -corre
        self._acomodar(salida, **kw)

    def _acomodar(self, salida, **kw):
        self._pieza = Acomodar(self.pa, self.geo, self.pg, self._base(), 0.0,
                               ve_si_se_mueve=self._ve_si_se_mueve(),
                               con_encoders=self._con_encoders, **kw)
        self._salida = salida
        self._pieza_inicio = None
        self._despues = self._acomodado
        self.etapa = ACOMODANDO

    def _acomodado(self):
        frente, izquierda, derecha = self._lecturas
        self._girar(self._base(), self._salida, izquierda=izquierda, derecha=derecha)

    def _girar(self, base, salida, izquierda=None, derecha=None):
        objetivo = rumbo_objetivo(base, salida)
        sentido = 0
        if salida == Mover.Goal.VUELTA:
            # Por la izquierda (al robot real le cuesta mas a la derecha, 03/12), salvo
            # que la derecha tenga claramente mas lugar
            izq = izquierda if izquierda is not None else 0.0
            der = derecha if derecha is not None else 0.0
            sentido = -1 if der - izq > MARGEN_VUELTA_DERECHA_CM else 1
        self._pieza = Giro(objetivo, sentido, self.pg, 0.0, self._ve_si_se_mueve(),
                           self.anticipo, self.giro_por_empujon)
        self._salida = salida
        self._pieza_inicio = None
        self._despues = self._girado
        self.etapa = GIRANDO

    def _girado(self):
        giro = self._pieza
        self.anticipo = giro.anticipo
        self.giro_por_empujon = giro.giro_por_empujon
        if giro.aviso:
            self.salidas.append((AVISO, giro.aviso))
        if giro.etapa != GIRO:
            # No se rinde enseguida (02/12: el robot real a veces tarda): reintenta el
            # mismo giro desde donde quedo, al mismo objetivo. Si tampoco, no se queda
            # parado esperando: contesta BLOQUEADA y pide mirar alrededor, asi el
            # detector vuelve a avisar el lugar y Decision / Mapeo eligen de nuevo.
            if self._reintentos < self.reintentos_giro:
                self._reintentos += 1
                self.salidas.append((AVISO, 'no pude girar (%s): reintento %d de %d' % (
                    giro.motivo, self._reintentos, self.reintentos_giro)))
                self._pieza = Giro(giro.objetivo, giro.sentido, self.pg, 0.0,
                                   self._ve_si_se_mueve(), self.anticipo, self.giro_por_empujon)
                self._pieza_inicio = None
                return
            self._terminar(Mover.Result.BLOQUEADA, 'no pude girar: %s (despues de %d '
                           'reintentos): pido mirar alrededor' % (giro.motivo, self._reintentos))
            self.salidas.append((PEDIR_MIRAR, None))
            return
        if self.fuente == FUENTE_IMU:
            if self.posicion.fijar_rumbo(self.angulo, self.desvio_max):
                self.salidas.append((AVISO, 'la IMU quedo lejos de un punto cardinal: revisar'))
        else:
            self.posicion.poner(self.posicion.x, self.posicion.y,
                                normalizar_angulo(self._base() + giro_de_salida(self._salida)))
        self.cardinal_guardado = None
        self.salidas.append((SALIDA_TOMADA, self._salida))
        self.salidas.append((REINICIAR_DETECTOR, None))
        self._terminar(Mover.Result.TERMINADA)
        self._empezar_a_avanzar()

    def _empezar_bandeja(self):
        if self.cardinal_guardado is None:
            self.cardinal_guardado = cardinal_mas_cercano(self.angulo)
        self.desde_la_bandeja = True
        self._pieza = AcercarBandeja(self.pb, 0.0)
        self._pieza_inicio = None
        self._despues = self._en_la_bandeja
        self.etapa = ACERCANDO_BANDEJA

    def _en_la_bandeja(self):
        bandeja = self._pieza
        if bandeja.etapa == EN_LA_BANDEJA:
            self._terminar(Mover.Result.TERMINADA)
        else:
            self._terminar(Mover.Result.BLOQUEADA, 'no llegue a la bandeja: ' + bandeja.motivo)

    def _empezar_acercarse(self):
        self.desde_la_bandeja = False
        if self.cardinal_guardado is None:
            self.cardinal_guardado = cardinal_mas_cercano(self.angulo)
        color = self.pedido[3]
        self._pieza = Acercar(self.pc, self.garra, self.pg, color, self.cardinal_guardado, 0.0,
                              self._ve_si_se_mueve(), self.anticipo)
        self._pieza_inicio = None
        self._despues = self._acercado
        self.etapa = ACERCANDO

    def _acercado(self):
        acercar = self._pieza
        self.anticipo = acercar.anticipo
        if acercar.etapa == ACERCO:
            self._terminar(Mover.Result.TERMINADA)
        else:
            self._terminar(Mover.Result.BLOQUEADA, 'no llegue al cubo: ' + acercar.motivo)

    def _pieza_paso(self, e):
        if self._pieza_inicio is None:      # el tiempo y la distancia de cada pieza arrancan en 0
            self._pieza_inicio = (e.ahora, self._avanzado_cm)
        t = e.ahora - self._pieza_inicio[0]
        cm = self._avanzado_cm - self._pieza_inicio[1]
        pieza = self._pieza
        if self.etapa == RETIRANDOSE:
            if -cm >= self._retirar_cm:
                self._acomodar(self._salida)        # sin objetivo: se endereza y verifica
                return (0.0, 0.0)
            return (-self.pc.velocidad_retroceso, 0.0)
        if self.etapa == ACERCANDO:
            orden = pieza.paso(self.angulo, e.detecciones, e.frente, e.izquierda, e.derecha, cm, t)
        elif self.etapa == ACERCANDO_BANDEJA:
            orden = pieza.paso(e.detecciones, e.frente, cm, t)
        elif self.etapa == ACOMODANDO:
            orden = pieza.paso(self.angulo, e.frente, e.izquierda, e.derecha, cm, t)
        else:
            orden = pieza.paso(self.angulo, cm, t)
        if hasattr(pieza, 'avisos'):
            self._pasar_avisos(pieza.avisos)
        if hasattr(pieza, 'servo_camara'):
            self._mandar_servo(pieza.servo_camara)
        if self.etapa == ACOMODANDO and pieza.termino() and pieza.aviso:
            self.salidas.append((AVISO, pieza.aviso))
        if pieza.termino():
            self._despues()
            return (0.0, 0.0)
        return orden

    # --- ayudas ----------------------------------------------------------------------

    def _terminar(self, resultado, aviso=''):
        if aviso:
            self.salidas.append((AVISO, aviso))
        if self.pedido is not None:
            self.salidas.append((RESULTADO, (self.pedido[0], resultado)))
            self.pedido = None
        self._base_pedido = None
        self.etapa = ESPERANDO
        self._pieza = None

    def _mandar_servo(self, grados):
        """Pide mover el servo de la camara si cambio al menos un grado."""
        if abs(grados - self.servo_camara) >= 1.0:
            self.servo_camara = grados
            self.salidas.append((SERVO_CAMARA, round(grados)))

    def _cancelar_pedido(self):
        if self.pedido is not None:
            self.salidas.append((RESULTADO, (self.pedido[0], Mover.Result.CANCELADA)))
            self.pedido = None
        self._base_pedido = None

    def _pasar_avisos(self, avisos):
        for texto in avisos:
            self.salidas.append((AVISO, texto))
        avisos.clear()
