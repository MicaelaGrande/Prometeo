# La libreta del recorrido: anota por donde paso el robot y que caminos probo.
#
# Funciona como un mapa de subte: importan las estaciones (lugares) y las vias
# que las unen (salidas), no el dibujo exacto del laberinto.
#
# Es Python comun, sin ROS, asi se puede probar sin robot y sin simulador.

import math
from dataclasses import dataclass, field
from typing import List, Optional

# El aviso del detector se llama igual que la hoja de la libreta (Lugar): aca se lo
# trae con otro nombre para no confundirlos.
from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar as AvisoLugar

# Los dos estados posibles de una salida.
# Se guardan en constantes para no escribir el texto a mano cada vez:
# un error de tipeo en una constante da error, y en un texto pasa de largo.
PENDIENTE = 'pendiente'  # todavia no la recorrimos entera
PROBADA = 'probada'      # la recorrimos entera: llegamos al lugar de la otra punta
# Una salida pasa a PROBADA recien al llegar al lugar siguiente (_unir), nunca antes.
# Si el robot sale y no llega (el giro fallo, o entro a buscar un cubo y volvio), sigue
# PENDIENTE: no sabemos que hay del otro lado. En una zona abierta, despues del cubo
# puede haber mas laberinto (incluso otro cubo). El costo es que a veces vuelve a
# entrar a un callejon que ya vio; la otra opcion (cerrarla) podria dejar una zona
# entera sin explorar, y eso no se corrige nunca.

# La largada (de donde parte el robot y donde estan los contenedores) es un lugar mas
# de la libreta, con el numero 0. No la avisa el detector (no tiene una forma que se
# reconozca: es donde ponen al robot): la libreta la crea sola, y Mapeo avisa cuando
# llega (llegar_a_la_largada).
LARGADA = 0

# Al volver por un camino conocido: antes de esta fraccion de lo que tardo ese tramo
# (y sin alejarse del lugar) todavia no pudo llegar al otro lado (ver anotar).
FRACCION_TRAMO_MINIMA = 0.5
PASADO_DEL_TRAMO_M = 0.5        # 11/12: anduvo mas que el tramo + esto y no encaja: se paso
TRAMO_CONFIABLE_M = 0.5         # 11/12: tramos mas cortos no se usan para eso
TIPO_LARGADA = 'largada'


def correccion_de_ancla(hoja, x, y, maximo_m):
    """Cuanto correr la posicion para anclar en hoja: (dx, dy) en metros, o None si
    el salto pasa maximo_m (0 = sin limite).

    08/12, robot real: volvio al 5 desde otra direccion y el detector lo noto en otro
    punto del cruce; anclar movio la posicion -71, -61 cm y despues confundio lugares.
    El error real de un tramo o dos es de 10-25 cm: un salto mas grande casi seguro
    es esa diferencia de "desde donde llego", no un error de la posicion.
    """
    dx, dy = hoja.x - x, hoja.y - y
    if maximo_m > 0 and math.hypot(dx, dy) > maximo_m:
        return None
    return dx, dy


# ===================== Puntos cardinales =====================
# La libreta anota las salidas en norte, sur, este y oeste, no en izquierda o derecha:
# "izquierda" cambia segun hacia donde mira el robot, y "norte" no. Asi reconoce el
# mismo lugar aunque llegue desde otro lado.
#
# No es el norte de verdad (Documentacion/ARQUITECTURA.md, seccion 6): norte = hacia donde miraba el
# robot al arrancar (orientacion 0 en /odom). Oeste es 90 grados (a su izquierda),
# sur 180 y este 270.
ESTE = 'este'
NORTE = 'norte'
OESTE = 'oeste'
SUR = 'sur'
# En el orden en que se gira a la izquierda: cada uno esta 90 grados mas que el anterior
RUMBOS = (NORTE, OESTE, SUR, ESTE)

# Cuantos cuartos de vuelta a la izquierda queda cada salida respecto del frente.
# VUELTA (de Mover) es "atras": por donde vino.
CUARTOS_DE_SALIDA = {
    AvisoLugar.ADELANTE: 0,
    AvisoLugar.IZQUIERDA: 1,
    Mover.Goal.VUELTA: 2,
    AvisoLugar.DERECHA: 3,
}


def rumbo_de(orientacion):
    """Hacia que punto cardinal mira el robot, con la orientacion de /odom (radianes).

    Redondea al mas cercano: en el laberinto todo va a 90 grados, y un robot que
    mira a 80 grados (girado de mas o de menos) igual va hacia el oeste.
    """
    cuartos = round(orientacion / (math.pi / 2)) % 4
    return RUMBOS[cuartos]


def direccion_de_salida(orientacion, salida):
    """Pasa una salida vista desde el robot (izquierda...) a un punto cardinal.

    Por ejemplo, mirando al norte (como al arrancar), la izquierda es el oeste.
    None si la salida no existe (un texto mal escrito).
    """
    cuartos = CUARTOS_DE_SALIDA.get(salida)
    if cuartos is None:
        return None
    return RUMBOS[(RUMBOS.index(rumbo_de(orientacion)) + cuartos) % 4]


def salida_hacia(orientacion, direccion):
    """Al reves: que salida (izquierda, adelante...) lleva hacia ese punto cardinal.

    La van a usar Exploracion y /volver para pedirle a /mover una salida de la libreta.
    """
    if direccion not in RUMBOS:
        return None
    cuartos = (RUMBOS.index(direccion) - RUMBOS.index(rumbo_de(orientacion))) % 4
    for salida, c in CUARTOS_DE_SALIDA.items():
        if c == cuartos:
            return salida


# @dataclass arma una clase que solo guarda datos, sin escribir todo el codigo
# que hace falta para crearla: alcanza con listar sus campos.
@dataclass
class Salida:
    """Un camino que sale de un lugar del laberinto."""

    # Hacia donde va: 'norte', 'sur', 'este' u 'oeste'.
    direccion: str

    # Si ya la recorrimos. Toda salida nueva arranca pendiente.
    estado: str = PENDIENTE

    # El numero del lugar al que lleva. None significa que todavia no lo sabemos.
    # LARGADA (0) = lleva a la largada: por ahi se vuelve al inicio.
    lleva_a: Optional[int] = None

    # Cuantos segundos tardo el robot en recorrer este tramo (para Dijkstra al volver).
    # None si todavia no lo recorrio entero.
    segundos: Optional[float] = None

    # Cuantos metros mide el tramo (de las ruedas: de donde llego al lugar hasta donde
    # aviso el siguiente). Volviendo por aca, menos de la mitad es que no llego (ver
    # _todavia_no_pudo_llegar). None si todavia no lo recorrio entero.
    metros: Optional[float] = None


@dataclass
class Lugar:
    """Un punto del laberinto que vale la pena recordar. Es una hoja de la libreta."""

    # Su identificacion: 0 (la largada), 1, 2, 3... Es lo que se guarda en Salida.lleva_a.
    numero: int

    # Donde esta, en metros, medido desde donde arranco el robot. Sale de /odom.
    x: float
    y: float

    # Que clase de lugar es: 'curva', 'bifurcacion', 'callejon' o 'largada'.
    tipo: str

    # Los caminos que salen de aca. Es una lista de objetos Salida.
    # field(default_factory=list) le da a cada Lugar su propia lista vacia.
    # Con un simple "= []", todos los lugares compartirian la misma.
    salidas: List[Salida] = field(default_factory=list)


# ===================== La libreta =====================

class Libreta:
    """Todas las hojas (Lugar) del recorrido. Empieza en cada ronda solo con la largada.

    anotar() recibe cada aviso del detector y hace una de dos cosas:
    - si el robot ya estuvo ahi, devuelve esa misma hoja (no la repite);
    - si no, agrega una hoja nueva.
    tomar_salida() anota por donde sale el robot. En el anotar() siguiente, esa
    salida y la del lugar al que llego quedan unidas (lleva_a), en los dos sentidos.

    La largada es la hoja 0, en (0, 0), con una sola salida: al norte (hacia donde
    mira el robot al arrancar). La libreta arranca "saliendo de la largada por el
    norte", asi el primer lugar queda unido a la largada como cualquier otro tramo.
    """

    def __init__(self, margen_m=0.30, segundos_mismo_lugar=8.0, margen_camino_m=1.0,
                 margen_cruce_m=0.0, margen_otro_m=0.40):
        # Cuanto se puede equivocar /odom: dos avisos a menos de esto pueden ser el
        # mismo lugar. Se ajusta probando (el robot real patina al girar).
        self.margen_m = margen_m
        # Si el detector avisa el MISMO lugar que se esta dejando antes de esto, el robot
        # sigue en el cruce (lo vio de nuevo al salir): no es haber llegado (ver anotar).
        self.segundos_mismo_lugar = segundos_mismo_lugar
        self.sigue_en_el_mismo = False
        # Si sale por una salida que ya sabe a donde lleva, el lugar al que llega es ese,
        # aunque la posicion este corrida hasta esto (ver anotar).
        self.margen_camino_m = margen_camino_m
        # Si el lugar al que lleva el camino esta lejos y encaja a medias, otro lugar con
        # la forma exacta a menos de esto (y mas cerca) gana (ver _otro_exacto).
        self.margen_otro_m = margen_otro_m
        # Si sale de un lugar "adelante" (sin girar, sin acomodarse en el medio), todavia
        # puede estar dentro del cruce hasta esto: un aviso ahi con salidas que ese lugar
        # ya tiene es el mismo cruce visto de nuevo (ver _el_mismo_cruce). 0 = apagado
        self.margen_cruce_m = margen_cruce_m
        self.llegada = None         # (x, y) donde llego al lugar actual (mapeo la corrige al anclar)
        self.salio_derecho = False  # la ultima salida fue "adelante"
        self.aviso = ''             # algo raro para el log de mapeo (mapeo lo vacia)
        # Cuando estuvo por ultima vez en cada lugar (numero -> orden de llegada). Lo usa
        # Exploracion para ir primero al lugar con pendientes visitado mas recientemente.
        self.visitas = 0
        self.ultima_visita = {}
        # La largada: no esta en self.lugares, porque esos son los que avisa el
        # detector y los que se buscan por posicion (buscar). Si estuviera, una curva
        # cerca del arranque se podria confundir con la largada.
        self.largada = Lugar(LARGADA, 0.0, 0.0, TIPO_LARGADA, [Salida(NORTE)])
        self.lugares = []
        self.actual = None          # la hoja del lugar donde esta el robot
        self.saliendo_por = None    # la Salida que tomo y todavia no llego a otro lugar
        self.hora_salida = None     # cuando la tomo (para medir el tramo)
        self.reconocido_sin_dudas = False   # el ultimo anotar() tenia un solo parecido
        self.arrancar()

    def todas_las_hojas(self):
        """La largada y todos los lugares (para dibujar la libreta o recorrerla)."""
        return [self.largada] + self.lugares

    def arrancar(self, ahora_s=None):
        """Arranca la ronda: el robot sale de la largada hacia el norte.

        ahora_s: la hora (segundos), para medir cuanto tarda hasta el primer lugar.
        """
        self.actual = self.largada
        self.saliendo_por = self.largada.salidas[0]
        self.hora_salida = ahora_s
        self.llegada = None         # sale de la largada (ver _desde)

    def llegar_a_la_largada(self, ahora_s=None):
        """Mapeo avisa que el robot llego a la largada (el detector no la reconoce).

        Es como anotar() para la largada: une el tramo por el que vino (por el norte de
        la largada) y la largada pasa a ser el lugar actual. Devuelve la hoja.
        """
        self._unir(self.largada, NORTE, ahora_s)
        self.actual = self.largada
        self.llegada = None         # el proximo tramo sale de la largada (ver _desde)
        return self.largada

    def anotar(self, tipo, x, y, orientacion, salidas, ahora_s=None):
        """Recibe un aviso del detector. Devuelve (hoja, es_nuevo).

        salidas: como las manda el detector (izquierda, adelante, derecha). Se pasan
        a puntos cardinales. Tambien se anota por donde vino (atras), ya PROBADA:
        es una salida mas de ese lugar, y por ahi se vuelve.
        ahora_s: la hora (segundos) para medir cuanto tardo el tramo desde tomar_salida.
        """
        direcciones = [direccion_de_salida(orientacion, s) for s in salidas]
        de_donde_vino = direccion_de_salida(orientacion, Mover.Goal.VUELTA)

        todas = set(direcciones) | {de_donde_vino}
        # 0. Recien salio por un camino conocido y sigue al lado del lugar: no llego.
        #    07/12: 1,3 s despues de salir del 7 (y a 13 cm) el detector lo volvio a
        #    avisar; "por el camino" dijo "llegue al 6", anclo 77 cm y el 6 de verdad
        #    quedo anotado como un 9 nuevo. Ese tramo habia tardado ~5 s.
        if self._todavia_no_pudo_llegar(x, y, ahora_s) or self._el_mismo_cruce(
                x, y, direcciones, ahora_s):
            self.sigue_en_el_mismo = True
            self.reconocido_sin_dudas = False
            return self.actual, False
        # 1. Por el camino: salio por una salida que ya recorrio y sabe a que lugar lleva.
        #    Llego ahi, aunque /odom se haya corrido mas que margen_m (hasta margen_camino_m)
        #    o el detector lo vea con una salida de mas o de menos.
        hoja = self._por_el_camino(x, y, todas, de_donde_vino)
        if hoja is not None:
            # Ancla la posicion solo si todo encaja (forma igual y cerca): si no, confia en
            # el camino para saber donde esta, pero no corre /odom por un lugar dudoso
            self.reconocido_sin_dudas = (self._camino_encaja
                                         and {s.direccion for s in hoja.salidas} == todas)
            self._sumar_salidas(hoja, todas)
            parecidos = [hoja]
        else:
            # 2. Por la posicion y la forma
            parecidos = self.parecidos(x, y, todas)
            hoja = self._mas_cercano(parecidos, x, y)
            # Para anclar la posicion: solo si lo reconocio sin dudas (misma forma y un
            # unico parecido). Uno compatible (ver abajo) no ancla.
            self.reconocido_sin_dudas = len(parecidos) == 1
        if hoja is None:
            hoja = self._mas_cercano(self.compatibles(x, y, todas, de_donde_vino), x, y)
            if hoja is not None:
                self._sumar_salidas(hoja, todas)
        # El detector volvio a avisar el lugar que recien deja (todavia esta en el
        # cruce): no llego a ningun lado. No se une (la salida no quedo recorrida, sigue
        # pendiente) y no se ancla. Si no, la salida quedaba "probada, lleva a si mismo"
        # sin haberla recorrido nunca. Rodear una isla y volver tarda mucho mas.
        self.sigue_en_el_mismo = (
            hoja is not None and hoja is self.actual and self.saliendo_por is not None
            and ahora_s is not None and self.hora_salida is not None
            and ahora_s - self.hora_salida < self.segundos_mismo_lugar)
        if self.sigue_en_el_mismo:
            self.reconocido_sin_dudas = False
            return hoja, False
        es_nuevo = hoja is None
        if es_nuevo:
            atras = Salida(de_donde_vino, PROBADA)
            hoja = Lugar(len(self.lugares) + 1, x, y, tipo,
                         [Salida(d) for d in direcciones] + [atras])
            self.lugares.append(hoja)
        self._unir(hoja, de_donde_vino, ahora_s, (x, y))
        self.actual = hoja
        self.llegada = (x, y)
        self.visitas += 1
        self.ultima_visita[hoja.numero] = self.visitas
        return hoja, es_nuevo

    def tomar_salida(self, orientacion, salida, ahora_s=None):
        """El robot sale del lugar actual por esa salida (izquierda, adelante...).

        Se acuerda de ella hasta llegar al lugar siguiente: recien ahi queda PROBADA.
        Devuelve esa Salida, o None si no hay lugar actual o no tiene esa salida.
        """
        if self.actual is None:
            return None
        direccion = direccion_de_salida(orientacion, salida)
        self.salio_derecho = salida == AvisoLugar.ADELANTE
        for camino in self.actual.salidas:
            if camino.direccion == direccion:
                self.saliendo_por = camino
                self.hora_salida = ahora_s
                return camino
        return None

    def _desde(self):
        """De donde salio el robot en este tramo: donde llego al lugar que deja (x, y)."""
        if self.llegada is not None:
            return self.llegada
        if self.actual is not None:
            return (self.actual.x, self.actual.y)      # la largada: (0, 0)
        return None

    def _unir(self, hoja, de_donde_vino, ahora_s=None, posicion=None):
        """Une la salida que tomo en el lugar anterior con la de este lugar por donde llego.

        Las dos quedan PROBADAS y cada una dice a que lugar lleva. Si llego a un lugar
        repetido (por ejemplo, despues de rodear una isla), asi se marca probado el
        camino por el que volvio, y Exploracion no lo repite.
        """
        if self.saliendo_por is None or self.actual is None:
            return
        anterior = self.actual
        segundos = None
        if ahora_s is not None and self.hora_salida is not None:
            segundos = ahora_s - self.hora_salida
        metros = None
        desde = self._desde()
        if posicion is not None and desde is not None:
            metros = math.hypot(posicion[0] - desde[0], posicion[1] - desde[1])
        self.saliendo_por.estado = PROBADA     # ahora si: la recorrio entera
        # Nunca se pisa un camino que ya se conocia: si se pierde, la libreta queda
        # partida y no sabe volver a la largada.
        if self.saliendo_por.lleva_a is None:
            self.saliendo_por.lleva_a = hoja.numero
            self.saliendo_por.segundos = segundos
            self.saliendo_por.metros = metros
        elif self.saliendo_por.lleva_a != hoja.numero:
            # suma al aviso que ya hubiera (por ejemplo el de _otro_exacto), no lo pisa
            self.aviso = (self.aviso + '. ' if self.aviso else '') + (
                          f'la salida {self.saliendo_por.direccion} del {anterior.numero} ya '
                          f'llevaba al {self.saliendo_por.lleva_a}: no la cambio por el '
                          f'{hoja.numero}')
        for camino in hoja.salidas:
            if camino.direccion == de_donde_vino:
                camino.estado = PROBADA
                if camino.lleva_a is None:
                    camino.lleva_a = anterior.numero
                    camino.segundos = segundos      # el mismo tramo, al reves
                    camino.metros = metros
        self.saliendo_por = None

    def buscar(self, x, y, direcciones):
        """La hoja de un lugar ya anotado que coincide, o None.

        Tienen que coincidir dos cosas (Documentacion/ARQUITECTURA.md, seccion 6):
        - la posicion, con el margen, porque /odom acumula error;
        - las direcciones de todas sus salidas (contando por donde vino). Asi no se
          confunde con otro lugar cercano que tiene otra forma.
        Si hay varios, el mas cercano.
        """
        return self._mas_cercano(self.parecidos(x, y, direcciones), x, y)

    def _todavia_no_pudo_llegar(self, x, y, ahora_s):
        """True si salio por un camino que ya recorrio y todavia no pudo llegar al otro lado.

        Si sabe cuantos metros mide el tramo: anduvo menos de la mitad (con las ruedas),
        este donde este. 10/12 16:08:18: volviendo del 7 al 6 (1,08 m), a los 37 cm el
        detector aviso una puerta falsa de recien doblar; "por el camino" dijo "llegue al
        6" (no lo frenaba la regla de abajo: estaba a 38 cm del 7, no a 30) y el 6 de
        verdad quedo anotado como un 9 nuevo. Se perdio ese anclado y el mapa se corrio.
        """
        camino = self.saliendo_por
        desde = self._desde()
        if camino is not None and camino.metros is not None and desde is not None:
            anduvo = math.hypot(x - desde[0], y - desde[1])
            # Y lo que falta tiene que ser mas que margen_m: en un tramo corto (10/12 15:04,
            # 24 cm) la mitad es menos que el error de la posicion y no se puede saber
            if (anduvo < FRACCION_TRAMO_MINIMA * camino.metros
                    and camino.metros - anduvo > self.margen_m):
                self.aviso = (f'anduve {anduvo * 100:.0f} cm de los {camino.metros * 100:.0f} '
                              f'del tramo al {camino.lleva_a}: todavia no llegue')
                return True
            return False
        return self._todavia_no_pudo_llegar_por_tiempo(x, y, ahora_s)

    def _todavia_no_pudo_llegar_por_tiempo(self, x, y, ahora_s):
        """Sin los metros del tramo (como antes): True si salio por un camino que ya recorrio, paso menos de la mitad de lo que
        tardo ese tramo y sigue cerca (margen_m) del lugar que deja: es el mismo lugar
        visto de nuevo al salir. Las dos cosas juntas: si la ida tuvo una pausa (la ESP32
        se reinicio), el tramo quedo largo, y una vuelta normal no debe parecer pronta."""
        camino = self.saliendo_por
        if (camino is None or camino.segundos is None or self.actual is None
                or ahora_s is None or self.hora_salida is None):
            return False
        pronto = ahora_s - self.hora_salida < FRACCION_TRAMO_MINIMA * camino.segundos
        cerca = math.hypot(self.actual.x - x, self.actual.y - y) <= self.margen_m
        return pronto and cerca

    def _el_mismo_cruce(self, x, y, direcciones, ahora_s):
        """True si el aviso es el mismo cruce que esta dejando, visto de nuevo.

        08/12 17:03: volvio al 1 y el detector lo noto al entrar al cruce (antes del
        medio). Salio "adelante" (sin girar ni acomodarse), a 45 cm el detector vio otra
        vez la salida de la largada y anoto un 4 nuevo: el mismo cruce. Igual al salir de
        una curva girando: el 6 a 18 cm del 5. Pasa si, antes de segundos_mismo_lugar:
        - las salidas que ve (sin contar por donde vino) son salidas del lugar que deja;
        - y esta cerca de donde llego a ese lugar: margen_cruce_m si salio "adelante"
          (no se acomodo en el medio), margen_m si giro (ya estaba en el medio). Una
          curva de verdad a 44 cm del 1 (la del 2, saliendo con un giro) no entra.
        """
        if (self.margen_cruce_m <= 0 or self.actual is None or self.llegada is None
                or self.saliendo_por is None or ahora_s is None or self.hora_salida is None
                or ahora_s - self.hora_salida >= self.segundos_mismo_lugar):
            return False
        if not set(direcciones) <= {s.direccion for s in self.actual.salidas}:
            return False
        maximo = self.margen_cruce_m if self.salio_derecho else self.margen_m
        return math.hypot(x - self.llegada[0], y - self.llegada[1]) <= maximo

    def corregir_llegada(self, dx, dy):
        """Mapeo anclo la posicion (la corrio dx, dy): la llegada se corre igual."""
        if self.llegada is not None:
            self.llegada = (self.llegada[0] + dx, self.llegada[1] + dy)

    def _por_el_camino(self, x, y, direcciones, de_donde_vino):
        """El lugar al que lleva la salida que esta recorriendo, si ya lo sabe.

        Confia en el camino (decidido 03/12, robot real: al volver de un callejon anotaba
        una curva nueva en vez de la que ya conocia): si la salida ya fue recorrida y
        lleva a un lugar, llego a ese lugar. Que no encaje la forma (una salida de mas o
        de menos, o sin la salida por donde llego) o la distancia (mas que
        margen_camino_m: /odom corrido) solo deja un aviso.
        """
        camino = self.saliendo_por
        if camino is None or camino.lleva_a is None or camino.lleva_a == LARGADA:
            return None
        destino = next((h for h in self.lugares if h.numero == camino.lleva_a), None)
        if destino is None:
            return None
        suyas = {s.direccion for s in destino.salidas}
        distancia = math.hypot(destino.x - x, destino.y - y)
        encaja = (de_donde_vino in suyas
                  and (suyas <= direcciones or direcciones <= suyas)
                  and distancia <= self.margen_camino_m)
        self._camino_encaja = encaja
        otro = self._otro_exacto(x, y, direcciones, destino, suyas, distancia)
        if otro is not None:
            self._camino_encaja = False     # no ancla en un lugar elegido asi
            self.aviso = (f'por el camino era el {destino.numero} (a {distancia:.2f} m, '
                          f'salidas {sorted(suyas)}), pero el {otro.numero} tiene la forma '
                          f'exacta y esta mas cerca: elijo el {otro.numero}')
            return otro
        # 11/12 19:40: volviendo del 4 al 3 (tramo de 0,92 m) el detector junto el 3 con la
        # curva siguiente y aviso a 2,33 m. Si no encaja y anduvo mucho mas que el tramo,
        # paso de largo: no confia en el camino (busca otro lugar o lo anota nuevo).
        # Solo con tramos de al menos TRAMO_CONFIABLE_M (los cortos se miden mal)
        desde = self._desde()
        if (not encaja and camino.metros is not None and camino.metros >= TRAMO_CONFIABLE_M
                and desde is not None):
            anduvo = math.hypot(x - desde[0], y - desde[1])
            if anduvo > camino.metros + PASADO_DEL_TRAMO_M:
                self.aviso = (f'por el camino tocaba el {destino.numero}, pero anduve '
                              f'{anduvo:.2f} m de un tramo de {camino.metros:.2f} y no encaja: '
                              f'me pase, no confio en el camino')
                self._camino_encaja = False
                return None
        if not encaja:
            self.aviso = (f'por el camino llegue al {destino.numero}, aunque lo que veo no '
                          f'encaja (salidas {sorted(direcciones)} contra {sorted(suyas)}, a '
                          f'{distancia:.2f} m): confio en el camino')
        return destino

    def _otro_exacto(self, x, y, direcciones, destino, suyas, distancia):
        """Otro lugar que le gana al destino del camino, o None.

        09/12 21:32: volviendo del 14 al oeste el detector no aviso el 11 (lo junto con
        el 12). Por el camino tocaba el 11 (a 65 cm, con una salida de mas), pero el 12
        estaba a 31 cm con la forma exacta. Gana otro lugar solo si:
        - el destino no tiene exactamente las salidas que se ven;
        - el destino esta lejos: a mas de margen_m (fuera de lo que se corre /odom);
        - el otro tiene exactamente las salidas que se ven (contando por donde vino);
        - el otro esta a menos de margen_otro_m y mas cerca que el destino.
        """
        if suyas == direcciones or distancia <= self.margen_m:
            return None
        candidatos = [
            hoja for hoja in self.lugares
            if hoja is not destino
            and {s.direccion for s in hoja.salidas} == direcciones
            and math.hypot(hoja.x - x, hoja.y - y) <= self.margen_otro_m
            and math.hypot(hoja.x - x, hoja.y - y) < distancia]
        return self._mas_cercano(candidatos, x, y)

    def parecidos(self, x, y, direcciones):
        """Todos los lugares anotados que coinciden en posicion (con el margen) y forma."""
        return [hoja for hoja in self.lugares
                if math.hypot(hoja.x - x, hoja.y - y) <= self.margen_m
                and {s.direccion for s in hoja.salidas} == direcciones]

    def compatibles(self, x, y, direcciones, de_donde_vino):
        """Lugares en la misma posicion con una salida de mas o de menos.

        El detector a veces no ve una salida (una bifurcacion que sale curva, segun
        de donde llega). Si en el margen hay un lugar cuyas salidas contienen a las
        del aviso, o al reves, es el mismo lugar visto distinto. Tiene que tener la
        salida por donde llego (por ahi se une). Los callejones (una sola salida) no
        cuentan: estarian contenidos en cualquier lugar cercano.
        """
        if len(direcciones) < 2:
            return []
        resultado = []
        for hoja in self.lugares:
            suyas = {s.direccion for s in hoja.salidas}
            if (len(suyas) >= 2 and de_donde_vino in suyas
                    and (suyas <= direcciones or direcciones <= suyas)
                    and math.hypot(hoja.x - x, hoja.y - y) <= self.margen_m):
                resultado.append(hoja)
        return resultado

    @staticmethod
    def _sumar_salidas(hoja, direcciones):
        """Agrega las salidas que esta vez vio y antes no, todavia sin probar."""
        suyas = {s.direccion for s in hoja.salidas}
        for direccion in sorted(direcciones - suyas):
            hoja.salidas.append(Salida(direccion))
        if len(hoja.salidas) >= 3 and hoja.tipo == 'curva':
            hoja.tipo = 'bifurcacion'

    @staticmethod
    def _mas_cercano(candidatos, x, y):
        if not candidatos:
            return None
        return min(candidatos, key=lambda hoja: math.hypot(hoja.x - x, hoja.y - y))
