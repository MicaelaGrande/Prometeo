#!/usr/bin/env python3
"""Reemplaza a los encoders de la ESP32: convierte la odometria de Gazebo en /velocidad_ruedas.

Publica lo mismo que timer_ruedas_callback() en main.c del firmware:
  /velocidad_ruedas  Float32MultiArray [vel izq m/s, vel der m/s, rpm izq, rpm der],
                     + = hacia adelante, cada periodo_s. Best effort, como la ESP32.
Gazebo (DiffDrive) calcula /odom con lo que giraron las ruedas, igual que los encoders:
si las ruedas patinan contra una pared, tambien cuentan. De ahi sale cada lado:
  izquierda = v - w * separacion / 2,   derecha = v + w * separacion / 2
Si /odom deja de llegar (Gazebo en pausa), no publica: el mover lo toma como "sin encoders".
Los valores estan en config/ruedas_sim.yaml.
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray


def velocidad_de_cada_lado(v, w, separacion_m):
    """(izquierda, derecha) en m/s, con el avance v (m/s) y el giro w (rad/s, + izquierda)."""
    return v - w * separacion_m / 2, v + w * separacion_m / 2


def a_rpm(velocidad_m_s, radio_m):
    """Vueltas por minuto de una rueda de ese radio que va a esa velocidad."""
    return velocidad_m_s / (2 * math.pi * radio_m) * 60


class RuedasSim(Node):

    def __init__(self):
        super().__init__('ruedas_sim')
        self.separacion_m = self.parametro('separacion_m')
        self.radio_m = self.parametro('radio_rueda_m')
        self.edad_max_s = self.parametro('edad_max_odom_s')
        self.odom = None            # (v, w, hora)
        self.create_subscription(Odometry, '/odom', self.al_medir, 10)
        self.pub = self.create_publisher(Float32MultiArray, '/velocidad_ruedas',
                                         qos_profile_sensor_data)
        self.create_timer(self.parametro('periodo_s'), self.publicar)

    def parametro(self, nombre):
        valor = self.declare_parameter(nombre, Parameter.Type.DOUBLE).value
        if valor is None:
            raise RuntimeError(
                f'Falta {nombre}: lanzar con gazebo.launch.py (config/ruedas_sim.yaml)')
        return valor

    def ahora_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def al_medir(self, msg):
        self.odom = (msg.twist.twist.linear.x, msg.twist.twist.angular.z, self.ahora_s())

    def publicar(self):
        if self.odom is None or self.ahora_s() - self.odom[2] > self.edad_max_s:
            return
        izquierda, derecha = velocidad_de_cada_lado(self.odom[0], self.odom[1], self.separacion_m)
        msg = Float32MultiArray()
        msg.data = [float(izquierda), float(derecha),
                    float(a_rpm(izquierda, self.radio_m)), float(a_rpm(derecha, self.radio_m))]
        self.pub.publish(msg)


def main():
    rclpy.init()
    nodo = RuedasSim()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
