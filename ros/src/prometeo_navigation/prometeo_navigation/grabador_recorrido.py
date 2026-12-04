#!/usr/bin/env python3
"""Graba cada recorrido autonomo en una carpeta (rosbag2), en esta compu.

    modo_actual pasa a "auto"   -> empieza a grabar en <dir_grabaciones>/<fecha_hora>/
    modo_actual pasa a "terminado", o relanzador/estado = REINICIANDO -> cierra la grabacion

Junto al bag deja meta.json (inicio, fin, como termino, commit de git). Para reproducirlo:
    ros2 bag play <carpeta>

Que topics se graban esta en config/grabacion.yaml. Las imagenes de la camara se graban solo con
grabar_video:=true (pesan mucho). Es un nodo de la compu: no toca la ESP32.
Lo arranca panel.launch.py solo con grabar:=true.
"""

import json
import os
import signal
import subprocess
from datetime import datetime

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from prometeo_navigation import grabacion


class GrabadorRecorrido(Node):

    def __init__(self):
        super().__init__('grabador_recorrido')
        self.dir_base = os.path.expanduser(
            self.declare_parameter('dir_grabaciones', '~/prometeo_runs').value)
        ns = self.declare_parameter('ns', 'prometeo').value
        relativos = self.declare_parameter('topics_ns', ['modo_actual']).value
        globales = self.declare_parameter('topics_globales', ['/rosout']).value
        self.grabar_video = self.declare_parameter('grabar_video', False).value
        self.topics_video = self.declare_parameter('topics_video', ['/vision/annotated/compressed']).value
        self.formato = self.declare_parameter('formato', 'mcap').value
        self.espera_cierre_s = self.declare_parameter('espera_cierre_s', 10.0).value

        self.topics = grabacion.armar_topics(ns, relativos, globales)
        if self.grabar_video:
            self.topics += list(self.topics_video)

        self.proceso = None
        self.carpeta = None
        self.inicio = None

        guardado = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'modo_actual', self.al_cambiar_modo, guardado)
        self.create_subscription(String, 'relanzador/estado', self.al_cambiar_relanzador, 10)
        self.create_timer(1.0, self.vigilar)
        self.get_logger().info(
            f'Listo. Grabo en {self.dir_base} cuando el modo pase a "auto" '
            f'({len(self.topics)} topics).')

    @property
    def grabando(self):
        return self.proceso is not None and self.proceso.poll() is None

    def al_cambiar_modo(self, msg):
        accion = grabacion.accion_por_modo(msg.data, self.grabando)
        if accion == grabacion.EMPEZAR:
            self.empezar()
        elif accion == grabacion.PARAR:
            self.parar('terminado')

    def al_cambiar_relanzador(self, msg):
        if grabacion.accion_por_relanzador(msg.data, self.grabando) == grabacion.PARAR:
            self.parar('reiniciado')

    def vigilar(self):
        """Si ros2 bag se cayo solo, se avisa (y se cierra el registro)."""
        if self.proceso is not None and self.proceso.poll() is not None:
            self.get_logger().error(
                f'ros2 bag record se cerro solo (codigo {self.proceso.returncode}).')
            self.parar('grabador_caido')

    def empezar(self):
        os.makedirs(self.dir_base, exist_ok=True)
        self.carpeta = os.path.join(self.dir_base, grabacion.nombre_carpeta())
        self.inicio = datetime.now()
        comando = grabacion.comando_grabar(self.carpeta, self.topics, self.formato)
        # start_new_session: grupo propio para cerrarlo entero con Ctrl+C
        self.proceso = subprocess.Popen(comando, start_new_session=True)
        self.get_logger().info(f'GRABANDO recorrido en {self.carpeta}')

    def parar(self, motivo):
        if self.proceso is None:
            return
        proceso, self.proceso = self.proceso, None
        if proceso.poll() is None:
            try:
                os.killpg(proceso.pid, signal.SIGINT)  # como Ctrl+C: cierra el bag bien
                proceso.wait(timeout=self.espera_cierre_s)
            except subprocess.TimeoutExpired:
                self.get_logger().warn('ros2 bag no cerro a tiempo: lo fuerzo (puede quedar incompleto)')
                os.killpg(proceso.pid, signal.SIGKILL)
                proceso.wait()
            except ProcessLookupError:
                pass
        self.guardar_meta(motivo)
        self.get_logger().info(f'Recorrido guardado ({motivo}): {self.carpeta}')

    def guardar_meta(self, motivo):
        try:
            commit = subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], capture_output=True,
                                    text=True, timeout=3).stdout.strip() or None
        except (OSError, subprocess.SubprocessError):
            commit = None
        meta = {
            'inicio': self.inicio.isoformat(timespec='seconds'),
            'fin': datetime.now().isoformat(timespec='seconds'),
            'motivo_fin': motivo,
            'topics': self.topics,
            'commit': commit,
        }
        os.makedirs(self.carpeta, exist_ok=True)
        with open(os.path.join(self.carpeta, 'meta.json'), 'w') as f:
            json.dump(meta, f, indent=2)

    def cerrar(self):
        if self.grabando:
            self.parar('nodo_cerrado')


def main(args=None):
    rclpy.init(args=args)
    nodo = GrabadorRecorrido()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
