#!/usr/bin/env python3
"""Relay del firmware de test de motores hacia topics numéricos, para PlotJuggler.

El firmware (main_test_motores.c) publica UN solo std_msgs/String con un JSON cada 250 ms
en /prometeo/motores_test/estado. PlotJuggler no sabe graficar dentro de un String, así
que este nodo lo parte en topics std_msgs/Float64 (uno por serie):

  <prefix>/duty/{A,B,C,D}      potencia aplicada a cada motor (-1..1)
  <prefix>/pid/{obj,meas,out,p,i,d,ff}/{A..D}   lazo de rpm del firmware (topic motores_test/pid)
  <prefix>/rpm_raw/{A..D}      rpm sin filtrar (rpm_med es la filtrada por encoder_get_rpm)
  <prefix>/pedido/{A..D}, sentido/{A..D}, pwm_ia/{A..D}, pwm_ib/{A..D}, falla, ramp_ms,
  <prefix>/tests_ok, tests_fallo   (solo con el firmware de test del driver nuevo)
  <prefix>/rpm_med/{A,B,C,D}   rpm medidas por el encoder (signo = sentido del duty)
  <prefix>/rpm_obj/{A,B,C,D}   rpm pedidas en modo rpm (0 = sin objetivo)
  <prefix>/rpm_err/{A,B,C,D}   rpm_obj - rpm_med, solo donde hay objetivo (si no, 0)
  <prefix>/vmax/{A,B,C,D}      potencia máxima del ciclo automático
  <prefix>/duty_prueba         duty del motor en prueba
  <prefix>/modo                0 pausa, 1 auto, 2 manual, 3 rpm (lazo PID del firmware)
  <prefix>/motor               motor en prueba: 0..3 = A..D, -1 = ninguno
  <prefix>/dir                 +1 adelante, -1 atrás, 0 detenido
  <prefix>/ciclo               ciclos completados
  <prefix>/kp, <prefix>/ki     ganancias del PI
  <prefix>/proteccion          1 = protección activa
  <prefix>/alarma_activa       1 si hay alarma
  <prefix>/failsafe            1 si los motores están en failsafe
  <prefix>/alarma              std_msgs/String con el texto de la alarma (solo al cambiar)

Los Float64 no llevan header: PlotJuggler usa el instante de recepción. Como el firmware
publica cada 250 ms, las series tienen esa resolución.

Uso:
  ros2 run my_robot_bringup motor_test_relay.py
  ros2 run my_robot_bringup motor_test_relay.py --ros-args -p out_prefix:=/prometeo/motores_test/plot
En PlotJuggler: Streaming -> ROS2 Topic Subscriber -> elegir los topics de <prefix>/....
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray, Float64, String

MOTORES = ("A", "B", "C", "D")
MODOS = {"pausa": 0, "auto": 1, "selftest": 1, "manual": 2, "rpm": 3}


class MotorTestRelay(Node):
    def __init__(self):
        super().__init__("motor_test_relay")
        self.declare_parameter("in_topic", "/prometeo/motores_test/estado")
        self.declare_parameter("out_prefix", "/prometeo/motores_test/plot")
        in_topic = self.get_parameter("in_topic").value
        self.prefix = self.get_parameter("out_prefix").value.rstrip("/")

        self.pubs = {}
        self.pub_alarma = self.create_publisher(String, f"{self.prefix}/alarma", 10)
        self.alarma_previa = None
        self.avisado_formato = False
        self.sub = self.create_subscription(String, in_topic, self.on_estado, 10)
        # Terminos de los PID del firmware (best effort, 100 ms): [obj, med, out, P, I, D, FF] x A..D
        self.sub_pid = self.create_subscription(Float32MultiArray, in_topic.rsplit("/", 1)[0] + "/pid",
                                                self.on_pid, qos_profile_sensor_data)
        self.get_logger().info(f"{in_topic} -> {self.prefix}/...")

    def publicar(self, nombre, valor):
        pub = self.pubs.get(nombre)
        if pub is None:
            pub = self.create_publisher(Float64, f"{self.prefix}/{nombre}", 10)
            self.pubs[nombre] = pub
        pub.publish(Float64(data=float(valor)))

    def serie(self, nombre, valores):
        for m, v in zip(MOTORES, valores):
            self.publicar(f"{nombre}/{m}", v)

    PID_CAMPOS = ("obj", "meas", "out", "p", "i", "d", "ff")

    def on_pid(self, msg):
        if len(msg.data) < len(self.PID_CAMPOS) * len(MOTORES):
            return
        for k, campo in enumerate(self.PID_CAMPOS):
            self.serie(f"pid/{campo}", msg.data[k * len(MOTORES):(k + 1) * len(MOTORES)])

    def on_estado(self, msg):
        try:
            e = json.loads(msg.data)
        except json.JSONDecodeError as ex:
            self.get_logger().warn(f"JSON inválido ({ex}): {msg.data[:80]!r}",
                                   throttle_duration_sec=5.0)
            return

        try:
            duties = e["duties"]
            rpm_med = e["rpm_med"]
            rpm_obj = e.get("rpm_obj", [0.0] * 4)
            self.serie("duty", duties)
            self.serie("rpm_med", rpm_med)
            self.serie("rpm_obj", rpm_obj)
            self.serie("rpm_err", [o - m if o else 0.0 for o, m in zip(rpm_obj, rpm_med)])
            vmax = e.get("vmax", {})
            self.serie("vmax", [vmax.get(m, 0.0) for m in MOTORES])

            self.publicar("duty_prueba", e.get("duty", 0.0))
            self.publicar("modo", MODOS.get(e.get("modo"), -1))
            motor = e.get("motor")
            self.publicar("motor", MOTORES.index(motor) if motor in MOTORES else -1)
            self.publicar("dir", {"adelante": 1, "atras": -1}.get(e.get("accion"), 0))
            self.publicar("ciclo", e.get("ciclo", 0))
            pid = e.get("pid", {})
            for g in ("kp", "ki", "kd", "kff"):
                if g in pid:
                    self.serie(f"pid_gain_{g}", pid[g])
            self.publicar("proteccion", bool(e.get("proteccion")))
            self.publicar("failsafe", bool(e.get("failsafe")))
            # Firmware de test del driver nuevo (campos extra; con el firmware viejo no existen)
            if "rpm_raw" in e:
                self.serie("rpm_raw", e["rpm_raw"])
            if "pwm" in e:
                self.serie("pedido", e["pedido"])
                self.serie("sentido", e["sentido"])
                for m, (ia, ib) in zip(MOTORES, e["pwm"]):
                    self.publicar(f"pwm_ia/{m}", ia)
                    self.publicar(f"pwm_ib/{m}", ib)
                self.publicar("falla", bool(e.get("falla")))
                self.publicar("ramp_ms", e.get("ramp_ms", 0))
                self.publicar("tests_ok", e.get("t_ok", 0))
                self.publicar("tests_fallo", e.get("t_fallo", 0))
            alarma = e.get("alarma")
            self.publicar("alarma_activa", alarma is not None)
        except (KeyError, TypeError) as ex:
            if not self.avisado_formato:
                self.get_logger().error(f"El JSON no tiene el formato esperado ({ex!r}): "
                                        f"¿firmware distinto?")
                self.avisado_formato = True
            return

        if alarma != self.alarma_previa:
            self.alarma_previa = alarma
            if alarma:
                self.pub_alarma.publish(String(data=alarma))
                self.get_logger().warn(f"ALARMA: {alarma}")


def main():
    rclpy.init()
    nodo = MotorTestRelay()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
