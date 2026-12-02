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
#   Un pedido nuevo mientras trabaja: cancela lo que hacia (CANCELADA) y atiende el
#   nuevo (decidido 01/12: Decision tiene la ultima palabra).
#
# Lo aprendido vive aca y lo comparten todas las piezas: el ancho del pasillo, la
# inercia del giro, el cardinal guardado antes del cubo y la posicion de laberinto.
# El angulo: IMU si esta LISTA; si no, encoders; si no, el tiempo (y avisa).
# Distancias en cm (la posicion en metros, como /odom), angulos en rad.

import math
from dataclasses import dataclass

from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar

from prometeo_navigation.acercar import TERMINADO as ACERCO, Acercar, parada_del_cubo
from prometeo_navigation.acomodar import (
    IZQUIERDA as PUERTA_IZQUIERDA, DERECHA as PUERTA_DERECHA, Acomodar,
    costado_necesario, objetivo_esquina, objetivo_puerta)
from prometeo_navigation.avanzar import CALLEJON, MIRAR_ALREDEDOR, AnchoAprendido, Avanzar
from prometeo_navigation.giro import (
    FUENTE_ENCODERS, FUENTE_IMU, TERMINADO as GIRO, Giro, elegir_fuente,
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
RETIRANDOSE = 'retirandose'    # despues del cubo: se aleja del cilindro antes de girar

# Lo que deja en 'salidas' para que el nodo lo publique: (TIPO, dato)
RESULTADO = 'resultado'                  # dato: (id del pedido, Mover.Result.X)
REINICIAR_DETECTOR = 'reiniciar_detector'
PEDIR_MIRAR = 'mirar_alrededor'
SALIDA_TOMADA = 'salida_tomada'          # dato: la salida
AVISAR_CALLEJON = 'callejon'             # dato: (x, y, orientacion) de la libreta
AVISO = 'aviso'                          # dato: texto para el panel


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


class Conductor:

    def __init__(self, geo, giro, acomodo, avance, acercar, garra,
                 separacion_efectiva_cm, desvio_max_cardinal):
        self.geo = geo
        self.pg = giro
        self.pa = acomodo
        self.pv = avance
        self.pc = acercar
        self.garra = garra
        self.separacion = separacion_efectiva_cm
        self.desvio_max = desvio_max_cardinal
        # Lo aprendido (dura toda la partida)
        self.posicion = PosicionLaberinto()
        self.ancho = AnchoAprendido(avance.lecturas_ancho, avance.variacion_ancho_cm, geo,
                                    avance.costado_max_pasillo_cm, avance.salto_ancho_cm)
        self.anticipo = 0.0
        self.cardinal_guardado = None
        # Estado
        self.etapa = QUIETO
        self.salidas = []
        self.angulo = 0.0              # rad; con IMU es la IMU, si no, estimado
        self.fuente = None
        self._fuente_avisada = FUENTE_IMU
        self.lugar = None              # el ultimo lugar que aviso el detector
        self.pedido = None             # (id, accion, salida, color)
        self._pieza = None
        self._despues = None
        self._avanzado_cm = 0.0        # total, para las piezas
        self._orden = (0.0, 0.0)
        self._lecturas = (None, None, None)
        self._con_encoders = False     # llegan encoders? (sin ellos, distancia = tiempo x vel)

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
        if self.etapa == AVANZANDO:
            self.etapa = ESPERANDO
            self._pieza = None

    def nuevo_pedido(self, id_pedido, accion, salida, color):
        """Devuelve False si no puede atenderlo (no esta en AUTO)."""
        if self.etapa == QUIETO:
            return False
        self._cancelar_pedido()                     # lo que hacia queda CANCELADO
        self.pedido = (id_pedido, accion, salida, color)
        if accion == Mover.Goal.ACERCARSE:
            self._empezar_acercarse()
        elif salida == Lugar.ADELANTE:
            self._girar(self._base(), Lugar.ADELANTE)
        elif salida in (Lugar.IZQUIERDA, Lugar.DERECHA, Mover.Goal.VUELTA):
            self._empezar_acomodo(salida)
        else:
            self._terminar(Mover.Result.BLOQUEADA, 'pedido raro: %s %s' % (accion, salida))
        return True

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
        self._lecturas = (e.frente, e.izquierda, e.derecha)
        self._con_encoders = e.ruedas is not None
        self._medir_angulo(e)
        delta = self._medir_avance(e)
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

    # --- medir --------------------------------------------------------------------

    def _medir_angulo(self, e):
        encoders = e.ruedas is not None
        fuente = elegir_fuente(e.imu_lista and e.imu_grados is not None, encoders)
        self.fuente = fuente
        # Avisa una vez cada vez que cambia, y solo si ya esta andando (al arrancar la
        # IMU todavia se esta calibrando)
        if self.etapa != QUIETO and fuente != self._fuente_avisada:
            if fuente != FUENTE_IMU:
                self.salidas.append((AVISO, 'giro sin IMU: uso %s' % fuente))
            self._fuente_avisada = fuente
        if fuente == FUENTE_IMU:
            self.angulo = normalizar_angulo(math.radians(e.imu_grados))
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

    def _empezar_a_avanzar(self):
        self.ancho.nuevo_pasillo()
        objetivo = costado_necesario(self.pa, self.geo)
        if self.ancho.valor is not None:
            objetivo = max(objetivo, self.ancho.valor / 2 - self.geo.costado_al_costado)
        self._pieza = Avanzar(self.pv, self.geo, self.pa, self.pg, self.ancho, self._base(),
                              objetivo, 0.0, self._ve_si_se_mueve())
        self.etapa = AVANZANDO

    def _avanzando(self, e):
        antes = self._pieza.avanzado_cm
        encoders_cm = self._medir_avance(e) if e.ruedas is not None else None
        orden = self._pieza.paso(self.angulo, e.frente, e.izquierda, e.derecha,
                                 encoders_cm, e.ahora, e.dt, e.frenado)
        self.posicion.avanzar((self._pieza.avanzado_cm - antes) / 100)
        self._pasar_avisos(self._pieza.avisos)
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
            self._retirar_cm = self._retiro_del_cilindro()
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
            if objetivo is not None:
                kw['objetivo_frente'] = objetivo
            else:
                kw['lado_puerta'] = (PUERTA_IZQUIERDA if salida == Lugar.IZQUIERDA
                                     else PUERTA_DERECHA)
                kw['ancho'] = self.ancho.valor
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
        if salida == Mover.Goal.VUELTA:   # hacia el costado con mas lugar (empate: izquierda)
            izq = izquierda if izquierda is not None else 0.0
            der = derecha if derecha is not None else 0.0
            sentido = 1 if izq >= der else -1
        self._pieza = Giro(objetivo, sentido, self.pg, 0.0, self._ve_si_se_mueve(),
                           self.anticipo)
        self._salida = salida
        self._pieza_inicio = None
        self._despues = self._girado
        self.etapa = GIRANDO

    def _girado(self):
        giro = self._pieza
        self.anticipo = giro.anticipo
        if giro.aviso:
            self.salidas.append((AVISO, giro.aviso))
        if giro.etapa != GIRO:
            self._terminar(Mover.Result.BLOQUEADA, 'no pude girar: ' + giro.motivo)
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

    def _empezar_acercarse(self):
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
        elif self.etapa == ACOMODANDO:
            orden = pieza.paso(self.angulo, e.frente, e.izquierda, e.derecha, cm, t)
        else:
            orden = pieza.paso(self.angulo, cm, t)
        if hasattr(pieza, 'avisos'):
            self._pasar_avisos(pieza.avisos)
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
        self.etapa = ESPERANDO
        self._pieza = None

    def _cancelar_pedido(self):
        if self.pedido is not None:
            self.salidas.append((RESULTADO, (self.pedido[0], Mover.Result.CANCELADA)))
            self.pedido = None

    def _pasar_avisos(self, avisos):
        for texto in avisos:
            self.salidas.append((AVISO, texto))
        avisos.clear()
