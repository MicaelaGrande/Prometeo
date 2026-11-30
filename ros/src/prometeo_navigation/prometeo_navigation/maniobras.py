# Las cuentas de /mover (T2): donde frenar para girar, cuanto girar, cuando termino
# el giro y donde esta el robot. Reescrito de cero el 2026-11-30.
#
# Son solo cuentas, sin ROS: se prueban sin robot (test/test_maniobras.py).
# - Angulos en radianes, positivo = a la izquierda (como en ROS y en /odom).
#   El mover pasa la IMU (grados) a radianes al recibirla.
# - Distancias de los ultrasonidos en cm (como lugares.py); la posicion en metros
#   (como /odom).
# - Nada de numeros sueltos: todo valor que se ajusta llega como argumento (el
#   mover lo lee de partida.yaml) y las medidas del robot llegan en una Geometria
#   (el mover la arma con robot.yaml).
#
# Quien manda en el giro (regla del equipo: la IMU solo se usa para girar):
#   1. la IMU, si esta LISTA;
#   2. si no, los encoders (angulo_por_encoders);
#   3. si tampoco, el tiempo.
# Los ultrasonidos nunca hacen girar de mas: solo avisan si no coinciden
# (giro_confirmado). Sin IMU, el mover los usa para confirmar de a pasos.

import math
from dataclasses import dataclass

from huggin_vision_msgs.msg import Detection
from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar

CUARTO_DE_VUELTA = math.pi / 2

# Cuanto girar para cada salida
GIRO_DE_SALIDA = {
    Lugar.IZQUIERDA: CUARTO_DE_VUELTA,
    Lugar.ADELANTE: 0.0,
    Lugar.DERECHA: -CUARTO_DE_VUELTA,
    Mover.Goal.VUELTA: math.pi,
}


@dataclass
class Geometria:
    """Medidas fijas del robot (cm), de robot.yaml. Las arma el mover.

    "Centro" = el centro de giro (el medio del rectangulo de las 4 ruedas).
    """
    frente_adelante: float      # del centro a la cara del sensor de adelante (14,25)
    costado_al_costado: float   # del centro a la cara de cada sensor de costado (7)
    costado_adelante: float     # cuanto estan adelante del centro los de costado (10,25)


# --- Angulos ------------------------------------------------------------------

def normalizar_angulo(angulo):
    """Lleva un angulo al rango -pi a pi (359 grados pasa a ser -1 grado).

    Sin esto, para ir de 179 a -179 grados (casi lo mismo) el robot creeria que
    tiene que dar casi una vuelta entera.
    """
    return math.atan2(math.sin(angulo), math.cos(angulo))


def giro_de_salida(salida):
    """Cuanto girar (rad, + izquierda) para tomar esa salida. None si no existe."""
    return GIRO_DE_SALIDA.get(salida)


def cardinal_mas_cercano(rumbo):
    """El cardinal (0, 90, 180 o -90 grados, en rad) mas cercano al rumbo.

    Los cardinales salen del 0 de la IMU: "Poner en 0" en la largada con el robot
    derecho en el pasillo.
    """
    return normalizar_angulo(round(rumbo / CUARTO_DE_VUELTA) * CUARTO_DE_VUELTA)


def desvio_de_cardinal(rumbo):
    """Cuanto esta corrido el rumbo de su cardinal mas cercano (rad, + izquierda)."""
    return normalizar_angulo(rumbo - cardinal_mas_cercano(rumbo))


def rumbo_objetivo(rumbo_actual, salida):
    """Hacia donde tiene que quedar mirando: el cardinal mas cercano + el giro.

    Si venia torcido 8 grados, el giro corrige esos 8 ademas de los 90: cada giro
    se endereza solo y los errores no se suman. Con ADELANTE (giro 0) solo se
    endereza: sirve despues de acercarse al cubo. None si la salida no existe.
    """
    giro = giro_de_salida(salida)
    if giro is None:
        return None
    return normalizar_angulo(cardinal_mas_cercano(rumbo_actual) + giro)


def error_de_giro(objetivo, actual, sentido, margen_media_vuelta):
    """Cuanto falta girar (rad, + izquierda). Negativo = falta a la derecha
    (por ejemplo, porque se paso: corrige para atras).

    En la media vuelta los dos lados estan empatados (180 grados) y el ruido de la
    IMU haria cambiar de lado en cada lectura. Por eso, mientras falte mas de
    pi - margen_media_vuelta, se respeta el sentido elegido al empezar (+1
    izquierda, -1 derecha). sentido 0 = sin preferencia.
    """
    error = normalizar_angulo(objetivo - actual)
    if sentido != 0 and abs(error) > math.pi - margen_media_vuelta:
        return math.copysign(abs(error), sentido)
    return error


def giro_terminado(error, tolerancia):
    """True si el error de giro (rad) ya esta dentro de la tolerancia."""
    return abs(error) <= tolerancia


def velocidad_de_giro(error, ganancia, giro_min, giro_max, tolerancia):
    """La velocidad de giro (rad/s) para corregir el error (rad). 0 = ya llego.

    Proporcional: rapido cuando falta mucho y despacio al final, para no pasarse.
    Nunca menos que giro_min (por debajo las ruedas no mueven al robot) ni mas
    que giro_max. El signo sigue al error: corrige para los dos lados.
    """
    if giro_terminado(error, tolerancia):
        return 0.0
    velocidad = min(max(ganancia * abs(error), giro_min), giro_max)
    return math.copysign(velocidad, error)


def angulo_por_encoders(avance_izquierda, avance_derecha, separacion_efectiva):
    """Cuanto giro (rad, + izquierda) segun lo que anduvo cada lado.

    Respaldo cuando no hay IMU. Las tres medidas en la misma unidad.
    separacion_efectiva NO es la distancia real entre ruedas: el robot gira
    derrapando (4 ruedas) y patina, asi que hay que calibrarla (en Gazebo dio 21 cm
    con 13,5 de separacion real).
    """
    return (avance_derecha - avance_izquierda) / separacion_efectiva


# --- Geometria del pasillo (cm) -------------------------------------------------

def ancho_pasillo(izquierda, derecha, geo):
    """Ancho del pasillo = lo que miden los costados + las dos caras al centro.

    None si falta un costado (o no hay eco: la pared esta lejos o no existe).
    """
    if izquierda is None or derecha is None:
        return None
    if math.isinf(izquierda) or math.isinf(derecha):
        return None
    return izquierda + derecha + 2 * geo.costado_al_costado


def frente_para_girar(ancho, geo):
    """Lo que tiene que medir el frente para que el CENTRO quede en el medio de la
    salida (a ancho/2 de la pared de adelante). Ahi gira sin rozar las esquinas.
    """
    return ancho / 2 - geo.frente_adelante


def frente_en_el_medio_de_la_puerta(frente_inicial, frente_final, geo):
    """Lo que mide el frente con el CENTRO en el medio de la puerta (cm), o None.

    La puerta empezo con el frente en F0 y termino en F1 (lo vieron los costados).
    El medio, para los costados, esta en (F0 + F1) / 2; pero estan adelante del
    centro, asi que el centro llega ahi recien cuando el frente mide eso menos
    costado_adelante. Puede quedar adelante o atras del robot.
    Con -1 (no hay dato) devuelve None.
    """
    if frente_inicial is None or frente_final is None:
        return None
    if frente_inicial < 0 or frente_final < 0:
        return None
    return (frente_inicial + frente_final) / 2 - geo.costado_adelante


def es_puerta(lugar):
    """True si el lugar fue una puerta: tiene F1 (el costado se volvio a cerrar)."""
    return lugar is not None and lugar.frente_final >= 0


def costado_esperado(frente_antes, geo):
    """Lo que tiene que medir el costado despues de girar 90 grados, si antes la
    pared de adelante media frente_antes.

    La pared esta a frente_antes + frente_adelante del centro, y gira sobre el
    centro: la pared queda a la misma distancia, pero la mide un sensor que
    sobresale menos (costado_al_costado). Con las medidas de hoy: F + 7,25.
    """
    return frente_antes + geo.frente_adelante - geo.costado_al_costado


# --- Confirmar el giro con los ultrasonidos (avisan, no mandan) -----------------

def frente_abierto(frente_cm, umbral_cm):
    """True si adelante hay pasillo (mide umbral_cm o mas, o sin eco). None sin dato."""
    if frente_cm is None:
        return None
    return frente_cm >= umbral_cm


# Como se confirma un giro (siempre con el robot QUIETO: girando, una pared en
# diagonal no devuelve bien el eco).
CON_COSTADO = 'con_costado'      # esquina: la pared de adelante pasa a estar al costado
CON_FRENTE = 'con_frente'        # media vuelta: adelante tiene que quedar el pasillo
SIN_CONFIRMAR = 'sin_confirmar'  # puerta: antes no habia pared adelante, no hay con que


def como_confirmar(salida, frente_antes_cm, umbral_cm):
    """Elige como confirmar el giro, segun la salida y lo que media el frente antes."""
    if salida == Mover.Goal.VUELTA:
        return CON_FRENTE
    if salida in (Lugar.IZQUIERDA, Lugar.DERECHA) and frente_abierto(
            frente_antes_cm, umbral_cm) is False:
        return CON_COSTADO
    return SIN_CONFIRMAR


def giro_confirmado(como, salida, izquierda_cm, derecha_cm, frente_cm,
                    frente_antes_cm, geo, tolerancia_cm, umbral_cm):
    """True si esta lectura (robot quieto) coincide con un giro bien hecho.

    CON_COSTADO, dos cosas a la vez:
      - la pared que estaba adelante tiene que medir costado_esperado desde el
        costado contrario al giro (doblo a la izquierda: queda a la derecha);
      - y el frente tiene que haber cambiado. Hace falta porque en el punto de giro
        el centro esta en el medio de los dos pasillos: si NO giro, el costado mide
        la pared del pasillo viejo, que esta a la misma distancia (en uno de 40 cm,
        las dos dan ~13). El costado solo no distingue; el frente si.
    CON_FRENTE: adelante tiene que estar el pasillo.
    None si falta el dato. SIN_CONFIRMAR siempre es True.
    """
    if como == SIN_CONFIRMAR:
        return True
    if como == CON_FRENTE:
        return frente_abierto(frente_cm, umbral_cm)
    costado = derecha_cm if salida == Lugar.IZQUIERDA else izquierda_cm
    if costado is None or frente_cm is None:
        return None
    pared_al_costado = abs(costado - costado_esperado(frente_antes_cm, geo)) <= tolerancia_cm
    frente_cambio = abs(frente_cm - frente_antes_cm) > tolerancia_cm   # inf tambien cambia
    return pared_al_costado and frente_cambio


# --- Donde esta el robot ----------------------------------------------------------

class PosicionLaberinto:
    """Donde esta el robot para la libreta: x, y (metros) y a que cardinal mira.

    - El cardinal: al terminar cada giro, el mas cercano a lo que marca la IMU
      (fijar_rumbo). Sin IMU, se suma el giro pedido (girar).
    - La distancia: la suma el mover (avanzar). De donde sale (encoders o tiempo
      por velocidad) esta pendiente de decidir.
    Orientacion 0 = el norte de la libreta = el 0 de la IMU.
    """

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.cuartos = 0   # cuartos de vuelta a la izquierda desde el norte (0 a 3)

    def orientacion(self):
        """En radianes, de -pi a pi, como /odom."""
        return normalizar_angulo(self.cuartos * CUARTO_DE_VUELTA)

    def avanzar(self, metros):
        """Suma lo avanzado en la direccion en que mira (negativo = retrocede)."""
        self.x += metros * math.cos(self.orientacion())
        self.y += metros * math.sin(self.orientacion())

    def girar(self, giro_rad):
        """Sin IMU: suma el giro pedido, redondeado a cuartos de vuelta."""
        self.cuartos = (self.cuartos + round(giro_rad / CUARTO_DE_VUELTA)) % 4

    def fijar_rumbo(self, rumbo_imu, desvio_max):
        """Con IMU: toma el cardinal mas cercano a lo que marca al terminar el giro.

        Devuelve True si la IMU estaba a mas de desvio_max (rad) de cualquier
        cardinal: algo anda mal y el mover tiene que avisar en el panel. Igual se
        queda con el mas cercano (no hay otro dato mejor).
        """
        self.cuartos = round(cardinal_mas_cercano(rumbo_imu) / CUARTO_DE_VUELTA) % 4
        return abs(desvio_de_cardinal(rumbo_imu)) > desvio_max

    def poner(self, x, y, orientacion):
        """La corrige (mapeo la usa en la largada: (0, 0) mirando al norte)."""
        self.x, self.y = x, y
        self.cuartos = round(orientacion / CUARTO_DE_VUELTA) % 4


# --- El cubo --------------------------------------------------------------------

def cubo_mas_cercano(detecciones, confianza_minima, color=''):
    """De lo que ve la camara, el cubo a ir (Detection), o None.

    Es un filtro: se queda con los cubos del color pedido (vacio = cualquiera) y
    con confianza suficiente. Casi siempre queda uno; si quedan varios, el mas
    cercano de verdad (la distancia, no solo cuanto esta adelante).
    La posicion viene en metros respecto del robot: x adelante, y a la izquierda.
    """
    cubos = [d for d in detecciones
             if d.kind == Detection.KIND_CUBE and d.confidence >= confianza_minima
             and (not color or d.color == color)]
    if not cubos:
        return None
    return min(cubos, key=lambda d: math.hypot(d.pose.position.x, d.pose.position.y))


def orden_para_acercarse(x, y, distancia_final, velocidad, velocidad_min, ganancia_giro,
                         giro_max, frenar_desde, angulo_max_avanzando):
    """(avance m/s, giro rad/s, llego) para ir hacia un cubo en (x, y) metros.

    PROVISORIO: el acercamiento se rediseña cuando se sepa donde tiene que quedar
    el cubo para la garra y desde que distancia la camara deja de verlo
    (PENDIENTES_NAVEGACION.md). Hoy apunta al cubo:
    - gira para tenerlo derecho adelante, proporcional al angulo;
    - si esta mas al costado que angulo_max_avanzando (rad), gira sin avanzar;
    - avanza cada vez mas lento desde frenar_desde metros, sin bajar de velocidad_min;
    - llego = True con el cubo a distancia_final o menos.
    """
    if x <= distancia_final:
        return 0.0, 0.0, True
    angulo = math.atan2(y, x)
    giro = max(-giro_max, min(giro_max, ganancia_giro * angulo))
    if abs(angulo) > angulo_max_avanzando:
        return 0.0, giro, False
    falta = x - distancia_final
    avance = velocidad if falta >= frenar_desde else max(
        velocidad_min, velocidad * falta / frenar_desde)
    return avance, giro, False


def giro_para_la_garra(x, y, garra_al_costado):
    """Cuanto girar en el lugar (rad, + izquierda) para que el cubo quede en la
    linea de la garra (que esta garra_al_costado a la izquierda del centro).

    x, y: donde ve la camara el cubo, desde el centro (x adelante, y izquierda).
    Todo en la misma unidad. Usa la posicion real: no hace falta que el cubo este
    perfectamente centrado antes. Gira sobre el centro, asi que la distancia al
    cubo no cambia; despues del giro el cubo tiene que verse con un angulo de
    asin(garra / distancia) a la izquierda.
    Ejemplo: cubo derecho adelante a 40, garra a 5 -> 7,2 grados a la derecha.
    None si el cubo esta mas cerca que la garra (girando no se puede alinear).
    """
    distancia = math.hypot(x, y)
    if distancia <= abs(garra_al_costado):
        return None
    return normalizar_angulo(math.atan2(y, x) - math.asin(garra_al_costado / distancia))


def avance_hasta_la_garra(x, y, garra_al_costado, garra_adelante):
    """Cuanto avanzar derecho, despues de giro_para_la_garra, para que el cubo
    quede donde lo agarra la garra. Negativo = retroceder. Misma unidad.

    Despues del giro el cubo esta a sqrt(distancia^2 - garra^2) adelante del
    centro (y garra_al_costado a la izquierda). Avanzando derecho se mantiene en
    la linea de la garra. Este tramo es a ciegas: la camara ya no ve el cubo.
    Ejemplo: cubo a 40, garra a 5 al costado y 18 adelante -> avanza 21,7.
    None si el cubo esta mas cerca que la garra.
    """
    distancia = math.hypot(x, y)
    if distancia <= abs(garra_al_costado):
        return None
    return math.sqrt(distancia ** 2 - garra_al_costado ** 2) - garra_adelante
