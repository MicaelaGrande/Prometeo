# Garra a mano: el nexo entre Decision y los operadores que mueven la garra.
#
# La garra no es autonoma: la mueven los operadores desde el panel (o el
# joystick). Este nodo NO mueve la garra: atiende la accion /brazo que pide
# Decision y espera a que los operadores avisen que terminaron.
#
#   1. Decision pide /brazo AGARRAR (llego al cubo) o SOLTAR (volvio a la bandeja).
#   2. Este nodo publica en /garra/pedido que hay que hacer, por ejemplo
#      "Agarrá el cubo ROJO" o "Soltá el cubo ROJO en la parte DERECHA de la bandeja".
#      El panel lo muestra y activa los botones Listo / No pude.
#   3. Los operadores mueven la garra y aprietan un boton: el panel publica
#      /garra/respuesta y este nodo le contesta a Decision LISTO o FALLO.
#   4. Si nadie aprieta nada en tiempo_max_brazo_s (partida.yaml), cuenta como
#      No pude (Decision reintenta o sigue con otra cosa).
#
# Mientras espera, el robot queda quieto: Decision no pide nada mas hasta la respuesta.
#
# Topics (los dos std_msgs/String con JSON):
#   /garra/pedido     {"id": 3, "accion": "agarrar", "color": "red", "lado": "",
#                      "texto": "Agarrá el cubo ROJO"}
#                     Sin nada pendiente: {"id": 3, "accion": ""}. Se repite cada
#                     segundo (y queda guardado, TRANSIENT_LOCAL): un panel que se
#                     conecta tarde lo recibe igual.
#   /garra/respuesta  {"id": 3, "resultado": "listo"}  (o "no_pude"). El id evita que
#                     un click viejo conteste un pedido nuevo.
#
# Se corre (lo lanza autonomia.launch.py con sin_brazo:=false):
#   ros2 run prometeo_decision garra_manual --ros-args --params-file .../partida.yaml

import json
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from prometeo_interfaces.action import Brazo

from prometeo_decision.logica import LADO_EN_LA_BANDEJA

# Lo que contestan los botones del panel
LISTO = 'listo'
NO_PUDE = 'no_pude'

COLOR_EN_CASTELLANO = {'red': 'ROJO', 'green': 'VERDE', 'blue': 'AZUL'}


def texto_del_pedido(accion, color):
    """Lo que el panel les muestra a los operadores."""
    cubo = f'el cubo {COLOR_EN_CASTELLANO[color]}' if color in COLOR_EN_CASTELLANO \
        else 'el cubo'
    if accion == Brazo.Goal.AGARRAR:
        return f'Agarrá {cubo}'
    if accion == Brazo.Goal.SOLTAR:
        lado = LADO_EN_LA_BANDEJA.get(color)
        if lado is None:
            return f'Soltá {cubo} en la bandeja'
        return f'Soltá {cubo} en la parte {lado.upper()} de la bandeja'
    return f'{accion} {cubo}'


def pedido(numero, accion='', color=''):
    """El JSON de /garra/pedido. accion vacia = no hay nada pendiente."""
    if not accion:
        return json.dumps({'id': numero, 'accion': ''})
    lado = LADO_EN_LA_BANDEJA.get(color, '') if accion == Brazo.Goal.SOLTAR else ''
    return json.dumps({'id': numero, 'accion': accion, 'color': color, 'lado': lado,
                       'texto': texto_del_pedido(accion, color)}, ensure_ascii=False)


def leer_respuesta(texto):
    """(id, resultado) de un /garra/respuesta, o None si no se entiende."""
    try:
        datos = json.loads(texto)
        numero, resultado = int(datos['id']), datos['resultado']
    except (ValueError, KeyError, TypeError):
        return None
    if resultado not in (LISTO, NO_PUDE):
        return None
    return numero, resultado


class Espera:
    """Un pedido de /brazo esperando la respuesta de los operadores."""

    def __init__(self, numero):
        self.numero = numero
        self.evento = threading.Event()
        self.resultado = None   # LISTO, NO_PUDE, o None si se reemplazo o se acabo el tiempo

    def contestar(self, resultado):
        self.resultado = resultado
        self.evento.set()


class GarraManual(Node):

    def __init__(self):
        super().__init__('garra_manual')
        # El mismo tiempo que espera Decision (partida.yaml), asi el panel deja de
        # mostrar el pedido cuando Decision ya lo dio por fallado.
        self.tiempo_max = self.declare_parameter(
            'tiempo_max_brazo_s', Parameter.Type.DOUBLE).value
        if self.tiempo_max is None:
            raise RuntimeError(
                'Falta tiempo_max_brazo_s: lanzar con autonomia.launch.py, o agregar '
                '--ros-args --params-file .../my_robot_bringup/config/partida.yaml')

        self.candado = threading.Lock()
        self.numero = 0          # id del ultimo pedido
        self.espera = None       # la Espera del pedido pendiente, o None
        self.ultimo_pedido = pedido(0)   # lo ultimo publicado en /garra/pedido

        grupo = ReentrantCallbackGroup()   # la respuesta llega mientras /brazo espera
        guardado = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_pedido = self.create_publisher(String, '/garra/pedido', guardado)
        self.create_subscription(String, '/garra/respuesta', self.al_responder, 10,
                                 callback_group=grupo)
        ActionServer(self, Brazo, '/brazo', self.atender,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=grupo)
        self.publicar_pedido(pedido(0))
        self.create_timer(1.0, lambda: self.publicar_pedido(self.ultimo_pedido))
        self.get_logger().info(
            f'Garra a mano lista: espera Listo / No pude hasta {self.tiempo_max:.0f} s')

    def publicar_pedido(self, texto):
        self.ultimo_pedido = texto
        self.pub_pedido.publish(String(data=texto))

    def atender(self, goal_handle):
        """Un pedido de Decision: lo muestra en el panel y espera los botones."""
        accion, color = goal_handle.request.accion, goal_handle.request.color
        with self.candado:
            if self.espera is not None:
                self.espera.contestar(None)   # llego uno nuevo: el viejo termina como fallo
            self.numero += 1
            espera = self.espera = Espera(self.numero)
        self.publicar_pedido(pedido(espera.numero, accion, color))
        self.get_logger().info(f'Pedido {espera.numero}: {texto_del_pedido(accion, color)}')

        fin = time.monotonic() + self.tiempo_max
        cancelado = False
        while not espera.evento.wait(0.1):
            if goal_handle.is_cancel_requested:
                cancelado = True
                break
            if time.monotonic() >= fin:
                self.get_logger().warn(
                    f'Pedido {espera.numero}: nadie contesto en {self.tiempo_max:.0f} s, '
                    'cuenta como No pude')
                break

        with self.candado:
            if self.espera is espera:
                self.espera = None
                self.publicar_pedido(pedido(espera.numero))

        resultado = Brazo.Result.LISTO if espera.resultado == LISTO else Brazo.Result.FALLO
        if cancelado:
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        self.get_logger().info(f'Pedido {espera.numero}: {resultado}')
        return Brazo.Result(resultado=resultado)

    def al_responder(self, msg):
        respuesta = leer_respuesta(msg.data)
        if respuesta is None:
            self.get_logger().warn(f'/garra/respuesta que no entiendo: {msg.data!r}')
            return
        numero, resultado = respuesta
        with self.candado:
            if self.espera is None or self.espera.numero != numero:
                self.get_logger().info(f'Respuesta {resultado} para el pedido {numero}, '
                                       'que ya no esta pendiente: no cuenta')
                return
            self.espera.contestar(resultado)


def main():
    rclpy.init()
    nodo = GarraManual()
    ejecutor = MultiThreadedExecutor()
    ejecutor.add_node(nodo)
    try:
        ejecutor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
