#!/usr/bin/env python3
"""Parametros de ROS para sintonizar el lazo de rpm del firmware de TEST DE TRACCION.

El firmware (firmware/micro_ros/main/main_test_traccion.c) no tiene servidor de parametros (la
libreria de micro-ROS esta compilada con 1 solo servicio). Este nodo hace de puente:

  parametros de este nodo  --(al cambiar)-->  /prometeo/traccion_test/pid/set     Float32MultiArray
  parametros de este nodo  <--(al arrancar)--  /prometeo/traccion_test/pid/actual  Float32MultiArray

Orden de los arrays: [kp, ki, kd, kff, kp_w, ki_w, corr_izq, corr_der, proteccion]
(pid/actual trae ademas al final el id de arranque del firmware)

Parametros (unidades con rpm medida y duty 0..1 de salida):
  kp, ki, kd, kff      PID por rueda (y el de velocidad del modo por lado)
                       duty/rpm, duty/(rpm*s), duty*s/rpm, duty/rpm
  kp_w, ki_w           PID de sincronia entre lados (solo modo por lado)
  corr_izq, corr_der   correccion de rpm por lado, % (-20..20)
  proteccion           alarma de rueda trabada

Al arrancar toma los valores que tiene el firmware (los de menuconfig). Si el firmware se
reinicia (cambia el id de arranque: volvio a menuconfig) le vuelve a mandar los de este nodo.
Si otro cambia las ganancias (el panel web, ros2 topic pub) este nodo toma esos valores.

Uso:
  ros2 run my_robot_bringup traccion_tuner.py
  ros2 param set /traccion_tuner kp 0.003
  ros2 run rqt_reconfigure rqt_reconfigure      (sliders)
  ros2 param dump /traccion_tuner               (para pasar los valores a menuconfig: ver el log, *_E4)
"""
import math
import time

import rclpy
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float32MultiArray

# nombre, maximo, paso del slider, descripcion. Los maximos son los de menuconfig (10000 x1e-4, 20 %):
# si fueran menores, no se podrian tomar los valores del firmware.
GANANCIAS = (
    ("kp", 1.0, 0.0001, "PID por rueda: kp [duty/rpm]"),
    ("ki", 1.0, 0.0001, "PID por rueda: ki [duty/(rpm*s)]"),
    ("kd", 1.0, 0.0001, "PID por rueda: kd [duty*s/rpm]"),
    ("kff", 1.0, 0.0001, "Prealimentacion [duty/rpm]"),
    ("kp_w", 1.0, 0.0001, "Sincronia entre lados: kp [salida/rpm de diferencia]"),
    ("ki_w", 1.0, 0.0001, "Sincronia entre lados: ki [salida/(rpm*s) de diferencia]"),
    ("corr_izq", 20.0, 0.1, "Correccion de rpm del lado izquierdo [%]"),
    ("corr_der", 20.0, 0.1, "Correccion de rpm del lado derecho [%]"),
)
ORDEN = [g[0] for g in GANANCIAS] + ["proteccion"]
# Nombre en menuconfig (x1e-4 o x0,1 %) para pasar lo sintonizado al sdkconfig
KCONFIG = {
    "kp": ("PROMETEO_LAZO_KP_E4", 1e4), "ki": ("PROMETEO_LAZO_KI_E4", 1e4),
    "kd": ("PROMETEO_LAZO_KD_E4", 1e4), "kff": ("PROMETEO_LAZO_KFF_E4", 1e4),
    "kp_w": ("PROMETEO_LAZO_KP_W_E4", 1e4), "ki_w": ("PROMETEO_LAZO_KI_W_E4", 1e4),
    "corr_izq": ("PROMETEO_LAZO_CORR_IZQ_E1", 10), "corr_der": ("PROMETEO_LAZO_CORR_DER_E1", 10),
}


def iguales(a, b):
    return math.isclose(a, b, rel_tol=1e-4, abs_tol=1e-7)


class TraccionTuner(Node):
    def __init__(self):
        super().__init__("traccion_tuner")
        self.declare_parameter("prefix", "/prometeo/traccion_test")
        prefix = self.get_parameter("prefix").value.rstrip("/")

        for nombre, maximo, paso, desc in GANANCIAS:
            minimo = -maximo if nombre.startswith("corr") else 0.0
            self.declare_parameter(nombre, 0.0, ParameterDescriptor(
                description=desc,
                floating_point_range=[FloatingPointRange(from_value=minimo, to_value=maximo, step=paso)]))
        self.declare_parameter("proteccion", True, ParameterDescriptor(
            description="Alarma y freno si una rueda con objetivo queda quieta"))

        self.sincronizado = False     # ya se tomaron los valores del firmware
        self.tomando = False          # set_parameters() desde pid/actual: no reenviar
        self.id_arranque = None       # del firmware: si cambia, se reinicio
        self.t_envio = 0.0            # despues de mandar, un pid/actual viejo no cuenta como cambio
        self.pub = self.create_publisher(Float32MultiArray, f"{prefix}/pid/set", 10)
        self.create_subscription(Float32MultiArray, f"{prefix}/pid/actual", self.on_actual, 10)
        self.add_on_set_parameters_callback(self.on_set)
        self.get_logger().info(f"Esperando {prefix}/pid/actual del firmware...")

    def valores(self):
        out = []
        for n in ORDEN:
            v = self.get_parameter(n).value
            out.append(float(v) if n != "proteccion" else (1.0 if v else 0.0))
        return out

    def enviar(self, valores):
        self.t_envio = time.monotonic()
        self.pub.publish(Float32MultiArray(data=[float(v) for v in valores]))

    def on_set(self, params):
        if self.tomando:
            return SetParametersResult(successful=True)
        if not self.sincronizado:
            return SetParametersResult(successful=False,
                                       reason="todavia no llego pid/actual del firmware (esta conectado?)")
        nuevos = self.valores()
        cambiados = []
        for p in params:
            if p.name not in ORDEN:
                continue
            i = ORDEN.index(p.name)
            if p.name == "proteccion":
                nuevos[i] = 1.0 if p.value else 0.0
            else:
                nuevos[i] = float(p.value)
            cambiados.append(p.name)
        if cambiados:
            # Solo los que cambiaron: el resto va NaN (= no tocar) por si otro tambien esta sintonizando
            msg = [nuevos[i] if ORDEN[i] in cambiados else math.nan for i in range(len(ORDEN))]
            self.enviar(msg)
            self.log_kconfig(cambiados, nuevos)
        return SetParametersResult(successful=True)

    def log_kconfig(self, nombres, valores):
        partes = []
        for n in nombres:
            if n in KCONFIG:
                k, esc = KCONFIG[n]
                partes.append(f"{n}={valores[ORDEN.index(n)]:g} (CONFIG_{k}={round(valores[ORDEN.index(n)] * esc)})")
            else:
                partes.append(f"{n}={valores[ORDEN.index(n)]:g}")
        self.get_logger().info("Enviado: " + ", ".join(partes))

    def on_actual(self, msg):
        fw = list(msg.data)
        if len(fw) < len(ORDEN):
            self.get_logger().warn(f"pid/actual con {len(fw)} valores, se esperaban {len(ORDEN)}")
            return
        id_fw = fw[len(ORDEN)] if len(fw) > len(ORDEN) else None
        fw = fw[:len(ORDEN)]
        if not self.sincronizado:
            self.tomar(fw)
            self.sincronizado = True
            self.id_arranque = id_fw
            self.get_logger().info("Valores del firmware: " + ", ".join(
                f"{n}={v:g}" for n, v in zip(ORDEN, fw)))
            return
        mios = self.valores()
        if all(iguales(a, b) for a, b in zip(mios, fw)):
            self.id_arranque = id_fw
            return
        if id_fw is None or id_fw != self.id_arranque:
            # Se reinicio (volvio a menuconfig), o firmware viejo sin id: manda lo de este nodo
            self.get_logger().warn("El firmware se reinicio: reenviando los valores de este nodo")
            self.id_arranque = id_fw
            self.enviar(mios)
        elif time.monotonic() - self.t_envio > 1.0:
            # Mismo arranque y valores distintos: los cambio otro (el panel web). Tomarlos.
            cambios = [f"{n}={v:g}" for n, v, m in zip(ORDEN, fw, mios) if not iguales(v, m)]
            self.get_logger().info("Cambiados desde afuera: " + ", ".join(cambios))
            self.tomar(fw)

    def tomar(self, fw):
        params = []
        for n, v in zip(ORDEN, fw):
            params.append(Parameter(n, value=(v >= 0.5) if n == "proteccion" else float(v)))
        self.tomando = True
        try:
            resultados = self.set_parameters(params)
        finally:
            self.tomando = False
        for p, r in zip(params, resultados):
            if not r.successful:
                self.get_logger().warn(f"No se pudo tomar {p.name}={p.value} del firmware: {r.reason}")


def main():
    rclpy.init()
    nodo = TraccionTuner()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
