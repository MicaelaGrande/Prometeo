#!/usr/bin/env python3
"""Reemplaza a la IMU de la ESP32: convierte la IMU de Gazebo en /imu/angulo e /imu/estado.

Publica lo mismo que main.c del firmware:
  /imu/angulo  Float32, grados -180..180, + = izquierda. Cuando cambia publicar_grados
               o cada publicar_max_s. Best effort, como la ESP32.
  /imu/estado  String JSON cada estado_periodo_s. En la simulacion: LISTA y sin deriva.
Escucha /imu/poner_cero (angulo = 0) y /imu/calibrar (no hace nada: Gazebo no deriva).
Los valores estan en config/imu_sim.yaml.
"""

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty, Float32, String


def yaw_grados(q):
    """El giro sobre el piso de una orientacion (cuaternion), en grados."""
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def normalizar(grados):
    """Lleva un angulo a -180..180, igual que imu_normalizar_grados() del firmware."""
    return (grados + 180.0) % 360.0 - 180.0


class ImuSim(Node):

    def __init__(self):
        super().__init__('imu_sim')
        self.publicar_grados = self.parametro('publicar_grados')
        self.publicar_max_s = self.parametro('publicar_max_s')
        periodo_estado_s = self.parametro('estado_periodo_s')

        self.yaw = None         # ultimo yaw de Gazebo (None = todavia no llego nada)
        self.cero = None        # el yaw que cuenta como 0
        self.ultimo = None      # ultimo angulo publicado
        self.hora_ultimo = None
        self.hora_inicio = None

        self.create_subscription(Imu, '/imu/datos', self.al_medir, qos_profile_sensor_data)
        self.create_subscription(Empty, '/imu/poner_cero', self.poner_en_cero, 10)
        self.create_subscription(Empty, '/imu/calibrar', self.calibrar, 10)
        self.pub_angulo = self.create_publisher(Float32, '/imu/angulo', qos_profile_sensor_data)
        self.pub_estado = self.create_publisher(String, '/imu/estado', 10)
        self.create_timer(periodo_estado_s, self.publicar_estado)

    def parametro(self, nombre):
        valor = self.declare_parameter(nombre, Parameter.Type.DOUBLE).value
        if valor is None:
            raise RuntimeError(f'Falta {nombre}: lanzar con gazebo.launch.py (config/imu_sim.yaml)')
        return valor

    def ahora_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def al_medir(self, msg):
        self.yaw = yaw_grados(msg.orientation)
        if self.cero is None:           # como la ESP32 al calibrar: arranca en 0
            self.cero = self.yaw
            self.hora_inicio = self.ahora_s()
        angulo = normalizar(self.yaw - self.cero)
        ahora = self.ahora_s()
        cambio = self.ultimo is None or abs(normalizar(angulo - self.ultimo)) >= self.publicar_grados
        toca = self.hora_ultimo is None or ahora - self.hora_ultimo >= self.publicar_max_s
        if cambio or toca:
            self.pub_angulo.publish(Float32(data=angulo))
            self.ultimo = angulo
            self.hora_ultimo = ahora

    def poner_en_cero(self, _msg):
        if self.yaw is not None:
            self.cero = self.yaw
            self.get_logger().info('Angulo en 0')

    def calibrar(self, _msg):
        self.get_logger().info('Calibrar: en la simulacion no hace falta (Gazebo no deriva)')

    def publicar_estado(self):
        lista = self.yaw is not None
        estado = {
            'estado': 'LISTA' if lista else 'CALIBRANDO',
            'deriva_dps': None,
            'mediciones': 0,
            'segundos': round(self.ahora_s() - self.hora_inicio) if lista else 0,
            'error_estimado': None,
        }
        self.pub_estado.publish(String(data=json.dumps(estado)))


def main():
    rclpy.init()
    nodo = ImuSim()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
