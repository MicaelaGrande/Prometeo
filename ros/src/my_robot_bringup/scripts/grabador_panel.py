#!/usr/bin/env python3
# PROVISORIO (11/12/2026): el grabador de grabar.sh, pero en el robot y manejado desde el panel.
# Se puede borrar entero (este archivo, su linea en CMakeLists.txt y en panel.launch.py, y la
# tarjeta "Grabacion" de panel.html).
#
# Graba TODOS los topics (salvo imagenes) en un archivo de texto, una linea por mensaje:
#     hora  topic  contenido        (los logs de /rosout:  hora  LOG nivel nodo: texto)
# Es el mismo formato que grabar.sh, asi sirven separar_garra.py, subir_garra.sh, etc.
#
#   /grabador/orden  (String "empezar" / "parar")  lo manda el boton del panel
#   la PRIMERA vez que la llave pasa a AUTO empieza solo (si no estaba grabando)
#   /grabador/estado (String JSON) cada 1 s: grabando, archivo, mensajes, segundos, mb
#
# Graba en el robot: no se corta si se cae la red de la compu. Los archivos quedan en
# carpeta (por defecto ~/Prometeo/ros/log/grabaciones, que git no sube). Para traerlos:
#   scp jetson2@JETSON2.local:~/Prometeo/ros/log/grabaciones/grabacion_HHMMSS.txt \
#       ~/Documentos/Robotica/grabar/
import json
import os
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String

SALTEAR_TIPOS = ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage',
                 'sensor_msgs/msg/PointCloud2')
SALTEAR_TOPICS = ('/parameter_events', '/grabador/estado', '/monitor/topicos')
NIVELES = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}


class GrabadorPanel(Node):

    def __init__(self):
        super().__init__('grabador_panel')
        self.carpeta = os.path.expanduser(
            self.declare_parameter('carpeta', '~/Prometeo/ros/log/grabaciones').value)
        os.makedirs(self.carpeta, exist_ok=True)
        self.archivo = None            # el archivo abierto, o None si no graba
        self.nombre = ''
        self.inicio = 0.0
        self.cuenta = 0
        self.subs = {}
        self.ya_hubo_auto = False
        # best effort: recibe tanto de publicadores best effort como reliable
        self.qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST, depth=50,
                              durability=DurabilityPolicy.VOLATILE)
        guardado = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_estado = self.create_publisher(String, '/grabador/estado', guardado)
        self.create_subscription(String, '/grabador/orden', self.al_ordenar, 10)
        self.create_subscription(String, '/prometeo/modo_actual', self.al_cambiar_modo, guardado)
        self.create_timer(1.0, self.cada_segundo)
        self.publicar_estado()
        self.get_logger().info(f'Grabador del panel listo (guarda en {self.carpeta})')

    # --- ordenes ------------------------------------------------------------------

    def al_ordenar(self, mensaje):
        if mensaje.data == 'empezar':
            self.empezar('boton del panel')
        elif mensaje.data == 'parar':
            self.parar()

    def al_cambiar_modo(self, mensaje):
        if mensaje.data == 'auto' and not self.ya_hubo_auto:
            self.ya_hubo_auto = True
            self.empezar('primera vez en automatico')

    def empezar(self, motivo):
        if self.archivo is not None:
            return
        self.nombre = 'grabacion_%s.txt' % time.strftime('%H%M%S')
        self.archivo = open(os.path.join(self.carpeta, self.nombre), 'w', buffering=1)
        self.inicio = time.time()
        self.cuenta = 0
        self.get_logger().info(f'Grabando en {self.nombre} ({motivo})')
        self.buscar_topics()
        self.publicar_estado()

    def parar(self):
        if self.archivo is None:
            return
        for sub in self.subs.values():
            if sub is not None:
                self.destroy_subscription(sub)
        self.subs = {}
        self.archivo.close()
        self.archivo = None
        self.get_logger().info(f'Grabacion terminada: {self.nombre} ({self.cuenta} mensajes)')
        self.publicar_estado()

    # --- grabar -------------------------------------------------------------------

    def escribir(self, texto):
        t = time.time()
        self.archivo.write('%s.%03d  %s\n' % (time.strftime('%H:%M:%S', time.localtime(t)),
                                             int(t * 1000) % 1000, texto))
        self.cuenta += 1

    def buscar_topics(self):
        for nombre, tipos in self.get_topic_names_and_types():
            if nombre in self.subs or nombre in SALTEAR_TOPICS or not tipos:
                continue
            tipo = tipos[0]
            if tipo in SALTEAR_TIPOS:
                continue
            try:
                clase = get_message(tipo)
            except (AttributeError, ModuleNotFoundError, ValueError):
                self.escribir('GRABADOR no conozco el tipo %s de %s' % (tipo, nombre))
                self.subs[nombre] = None
                continue
            self.subs[nombre] = self.create_subscription(
                clase, nombre, lambda m, n=nombre: self.al_llegar(n, m), self.qos)
            self.escribir('GRABADOR escucho %s (%s)' % (nombre, tipo))

    def al_llegar(self, nombre, m):
        if self.archivo is None:
            return
        if nombre == '/rosout':
            self.escribir('LOG %s %s: %s' % (NIVELES.get(m.level, m.level), m.name, m.msg))
            return
        try:
            contenido = dict(message_to_ordereddict(m))
        except Exception:   # noqa: BLE001 - un mensaje raro no tiene que cortar la grabacion
            contenido = str(m)
        self.escribir('%s %s' % (nombre, contenido))

    def cada_segundo(self):
        if self.archivo is not None:
            self.buscar_topics()            # topics nuevos (por ejemplo tras Reiniciar)
        self.publicar_estado()

    def publicar_estado(self):
        grabando = self.archivo is not None
        mb = 0.0
        if self.nombre:
            try:
                mb = os.path.getsize(os.path.join(self.carpeta, self.nombre)) / 1e6
            except OSError:
                pass
        self.pub_estado.publish(String(data=json.dumps({
            'grabando': grabando, 'archivo': self.nombre, 'mensajes': self.cuenta,
            'segundos': round(time.time() - self.inicio) if grabando else 0,
            'mb': round(mb, 1), 'carpeta': self.carpeta})))


def main():
    rclpy.init()
    nodo = GrabadorPanel()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if nodo.archivo is not None:
            nodo.archivo.close()


if __name__ == '__main__':
    main()
