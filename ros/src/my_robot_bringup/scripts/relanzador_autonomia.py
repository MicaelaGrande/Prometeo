#!/usr/bin/env python3
"""Abre autonomia.launch.py y la vuelve a abrir con el boton Reiniciar del panel.

Reiniciar = relanzar: se cierran detector_lugares, mover, mapeo, nodo_decision y el
selector (la llave) y se abren de nuevo, asi arrancan de cero (libreta vacia, Decision
sin cubos hechos, llave en MANUAL). La pagina, la camara y vision no se tocan: no
guardan nada del recorrido.

    reiniciar (Empty)           -> cierra y vuelve a abrir la autonomia
    relanzador/estado (String)  -> CORRIENDO, REINICIANDO o SE_CERRO_SOLA, cada 1 s

Si la autonomia se cae sola NO se reabre: eso taparia el error. Se avisa con
SE_CERRO_SOLA y se reabre recien cuando aprietan Reiniciar.

Todos los nodos que abre quedan en un GRUPO DE PROCESOS propio (start_new_session):
los programas abiertos juntos quedan marcados con el mismo numero. Asi se cierran todos
juntos y se puede comprobar que no quedo ninguno vivo (matar solo el "ros2 launch" puede
dejar nodos andando).

Lo arranca panel.launch.py.
"""

import os
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, String

CORRIENDO = 'CORRIENDO'
REINICIANDO = 'REINICIANDO'
SE_CERRO_SOLA = 'SE_CERRO_SOLA'


def esperar_que_no_quede_nadie(proceso, espera_max_s):
    """Espera a que no quede ningun proceso del grupo. True si se vaciaron a tiempo."""
    limite = time.monotonic() + espera_max_s
    while time.monotonic() < limite:
        proceso.poll()                 # recoge al "ros2 launch" si ya termino
        try:
            os.killpg(proceso.pid, 0)  # senal 0: no hace nada, solo pregunta si hay alguien
        except ProcessLookupError:
            return True                # no queda nadie del grupo
        time.sleep(0.1)
    return False


class Relanzador(Node):

    def __init__(self):
        super().__init__('relanzador_autonomia')
        # Las mismas opciones que se le pasarian a autonomia.launch.py a mano
        self.ns = self.declare_parameter('ns', 'prometeo').value
        self.sin_brazo = self.declare_parameter('sin_brazo', True).value
        self.espera_cierre_s = self.declare_parameter('espera_cierre_s', 10.0).value

        self.pub_estado = self.create_publisher(String, 'relanzador/estado', 10)
        self.create_subscription(Empty, 'reiniciar', self.al_reiniciar, 10)

        self.ocupado = threading.Lock()   # un solo reinicio a la vez
        self.proceso = None
        self.estado = CORRIENDO
        self.abrir()
        self.create_timer(1.0, self.mirar)

    def abrir(self):
        comando = ['ros2', 'launch', 'my_robot_bringup', 'autonomia.launch.py',
                   f'ns:={self.ns}', f'sin_brazo:={str(self.sin_brazo).lower()}']
        self.proceso = subprocess.Popen(comando, start_new_session=True)
        self.estado = CORRIENDO
        self.get_logger().info(f'Autonomia abierta (grupo {self.proceso.pid}): {" ".join(comando)}')

    def cerrar(self, espera_s):
        """Cierra todo el grupo: primero como Ctrl+C y, si no alcanza, a la fuerza."""
        if self.proceso is None:
            return
        grupo = self.proceso.pid
        # Ctrl+C solo a "ros2 launch": el cierra sus nodos en orden. Si se lo mandamos a
        # todo el grupo, a cada nodo le llega dos veces (de aca y de launch) y se cierran mal.
        self.proceso.send_signal(signal.SIGINT)
        if esperar_que_no_quede_nadie(self.proceso, espera_s):
            self.get_logger().info(f'Autonomia cerrada (grupo {grupo}): no quedo ningun nodo')
            return
        self.get_logger().warn(f'Quedaron nodos del grupo {grupo} despues de {espera_s} s: '
                               'se cierran a la fuerza')
        try:
            os.killpg(grupo, signal.SIGKILL)
        except ProcessLookupError:
            pass
        if not esperar_que_no_quede_nadie(self.proceso, 2.0):
            self.get_logger().error(f'Siguen vivos nodos del grupo {grupo}. '
                                    f'Revisar con: ps -o pid,cmd -g {grupo}')

    def al_reiniciar(self, _mensaje):
        if not self.ocupado.acquire(blocking=False):
            self.get_logger().info('Ya se esta reiniciando: se ignora el pedido')
            return
        # En otro hilo (una tarea en paralelo), para que ROS siga atendiendo mientras
        # espera que se cierren los nodos
        threading.Thread(target=self._reiniciar, daemon=True).start()

    def _reiniciar(self):
        try:
            self.estado = REINICIANDO
            self.publicar_estado()
            self.get_logger().info('Reiniciar: se cierra y se vuelve a abrir la autonomia')
            self.cerrar(self.espera_cierre_s)
            self.abrir()
        finally:
            self.ocupado.release()

    def mirar(self):
        """Cada 1 s: si la autonomia se cayo sola, avisar (sin reabrirla). Publicar el estado."""
        if (not self.ocupado.locked() and self.estado == CORRIENDO
                and self.proceso.poll() is not None):
            self.estado = SE_CERRO_SOLA
            self.get_logger().error(
                f'La autonomia se cerro sola (codigo {self.proceso.returncode}). '
                'No se reabre: mirar el error y apretar Reiniciar.')
        self.publicar_estado()

    def publicar_estado(self):
        self.pub_estado.publish(String(data=self.estado))


def main():
    rclpy.init()
    nodo = Relanzador()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Al cerrar el panel, cerrar tambien la autonomia: que no quede andando sola.
        # El Ctrl+C llega dos veces (de la terminal y de ros2 launch): desde aca se
        # ignoran los repetidos, para que no corten el cierre a la mitad.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        # 4 s y no 10: ros2 launch fuerza el cierre de este nodo a los 5 s.
        nodo.cerrar(4.0)
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
