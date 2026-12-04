#!/usr/bin/env python3
"""PROVISORIO (04/12/2026): compara la velocidad de giro pedida con la que mide la IMU.

Para que sirve: el mover pide giros en rad/s (giro_min/giro_max en partida.yaml), pero
la ESP32 los pasa a rpm de rueda y en el piso las ruedas patinan (skid-steer). No sabemos
cuanto gira de verdad el robot por cada rad/s pedido, ni cuanto se pasa al frenar.
Este script gira en el lugar a varias velocidades y, para cada una, mide:
  - la velocidad de giro REAL con la IMU (la pendiente del angulo en la parte pareja
    del giro, sin el arranque ni el frenado),
  - la que dicen las ruedas (/velocidad, angular.z, la calcula la ESP32 con los encoders),
  - cuanto se paso del angulo pedido por inercia despues de mandar 0.

Cuando terminemos de medir se puede BORRAR: este archivo y su linea en
my_robot_bringup/CMakeLists.txt (install PROGRAMS ... scripts/medir_giro.py).

Como usarlo (en la Jetson, con el robot prendido):
  1. Panel en MANUAL, IMU calibrada (luz verde) y el robot en un lugar con espacio para
     girar. No tocar el teclado/joystick mientras corre (usa cmd_vel_manual, como el panel).
  2. ros2 run my_robot_bringup medir_giro.py
     Opciones: --ros-args -p giros:="[0.6, 0.85, 0.9, 1.1]" -p angulo_grados:=90.0
  3. Hace cada velocidad a la izquierda y despues a la derecha (asi vuelve mas o menos
     a donde estaba). Al final muestra una tabla.

Seguridad: corta un giro si no llega a angulo_grados en tiempo_max_s (patina o se trabo),
o si deja de llegar la IMU. Ctrl+C manda 0 antes de salir.
"""
import json
import math
import statistics
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Float32, String

HZ = 20.0                 # ordenes por segundo (la ESP32 frena si pasan 300 ms sin ordenes)
SIN_IMU_S = 1.0           # la IMU manda al menos cada 200 ms: mas que esto es un corte
INERCIA_S = 1.5           # despues de mandar 0, cuanto se espera para ver donde quedo
PAUSA_S = 1.5             # entre un giro y el siguiente
TRAMO_PAREJO = (0.3, 0.8)  # la velocidad se mide entre el 30 % y el 80 % del angulo
ESPERA_S = 10.0           # al arrancar, cuanto espera el modo y los datos del robot


def diferencia_grados(a, b):
    """a - b llevado a (-180, 180]: de 179 a -179 son 2 grados, no 358."""
    return (a - b + 180.0) % 360.0 - 180.0


def pendiente(puntos):
    """Recta por minimos cuadrados: grados por segundo. puntos = [(t, grados), ...]."""
    if len(puntos) < 3:
        return float('nan')
    tm = statistics.mean(t for t, _ in puntos)
    am = statistics.mean(a for _, a in puntos)
    num = sum((t - tm) * (a - am) for t, a in puntos)
    den = sum((t - tm) ** 2 for t, _ in puntos)
    return num / den if den > 0 else float('nan')


class MedirGiro(Node):
    def __init__(self):
        super().__init__('medir_giro_provisorio')
        self.declare_parameter('giros', [0.6, 0.85, 0.9, 1.1])   # rad/s pedidos
        self.declare_parameter('angulo_grados', 90.0)
        self.declare_parameter('tiempo_max_s', 8.0)
        self.declare_parameter('ns', '/prometeo')
        self.giros = [float(g) for g in self.get_parameter('giros').value]
        self.angulo = float(self.get_parameter('angulo_grados').value)
        self.tiempo_max = float(self.get_parameter('tiempo_max_s').value)
        ns = self.get_parameter('ns').value

        self.pub = self.create_publisher(Twist, ns + '/cmd_vel_manual', 10)
        self.create_subscription(Float32, ns + '/imu/angulo', self.al_girar_imu, qos_profile_sensor_data)
        self.create_subscription(String, ns + '/imu/estado', self.al_estado_imu, qos_profile_sensor_data)
        self.create_subscription(Twist, ns + '/velocidad', self.al_medir_velocidad, qos_profile_sensor_data)
        modo_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, ns + '/modo_actual', self.al_cambiar_modo, modo_qos)
        self.create_timer(1.0 / HZ, self.mandar)

        self.lock = threading.Lock()
        self.modo = None
        self.imu_estado = None
        self.orden = 0.0             # rad/s que se mandan
        self.mandando = False        # False: no publica nada (no le pisa el canal al panel)
        self.girado = 0.0            # grados acumulados desde que empezo el giro (sin saltos en 180)
        self.imu_ultimo = None       # ultimo angulo crudo de la IMU
        self.hora_imu = None
        self.muestras = []           # (hora, girado) del giro actual
        self.ruedas = []             # (hora, rad/s segun las ruedas) del giro actual

    # --- lo que llega del robot ----------------------------------------------------
    def al_cambiar_modo(self, m):
        self.modo = m.data

    def al_estado_imu(self, m):
        try:
            self.imu_estado = json.loads(m.data).get('estado')
        except ValueError:
            pass

    def al_girar_imu(self, m):
        ahora = time.monotonic()
        with self.lock:
            if self.imu_ultimo is not None:
                self.girado += diferencia_grados(m.data, self.imu_ultimo)
            self.imu_ultimo = m.data
            self.hora_imu = ahora
            self.muestras.append((ahora, self.girado))

    def al_medir_velocidad(self, m):
        with self.lock:
            self.ruedas.append((time.monotonic(), m.angular.z))

    def mandar(self):
        if not self.mandando:
            return
        t = Twist()
        t.angular.z = self.orden
        self.pub.publish(t)

    # --- un giro -------------------------------------------------------------------
    def un_giro(self, w):
        """Gira a w rad/s (+ izquierda) hasta angulo_grados. Devuelve un dict."""
        signo = 1.0 if w > 0 else -1.0
        with self.lock:
            self.girado = 0.0
            self.muestras = [(time.monotonic(), 0.0)]
            self.ruedas = []
        inicio = time.monotonic()
        self.orden = w
        self.mandando = True
        motivo = None
        while True:
            time.sleep(0.01)
            ahora = time.monotonic()
            with self.lock:
                girado = self.girado * signo
                hora_imu = self.hora_imu
            if girado >= self.angulo:
                break
            if hora_imu is None or ahora - hora_imu > SIN_IMU_S:
                motivo = 'no llega la IMU'
                break
            if ahora - inicio > self.tiempo_max:
                motivo = 'no llego a %.0f grados en %.0f s (giro %.0f)' % (self.angulo, self.tiempo_max, girado)
                break
        hora_freno = time.monotonic()
        with self.lock:
            al_frenar = self.girado * signo
        self.orden = 0.0
        time.sleep(INERCIA_S)
        self.mandando = False
        with self.lock:
            final = self.girado * signo
            muestras = [(t, a * signo) for t, a in self.muestras]
            ruedas = [(t, v * signo) for t, v in self.ruedas]

        # Velocidad real: pendiente en la parte pareja (entre el 30 % y el 80 % de lo girado)
        hasta = max(al_frenar, 1.0)
        parejo = [(t, a) for t, a in muestras
                  if t <= hora_freno and TRAMO_PAREJO[0] * hasta <= a <= TRAMO_PAREJO[1] * hasta]
        if parejo:
            t0, t1 = parejo[0][0], parejo[-1][0]
        else:
            t0, t1 = inicio, hora_freno
        imu_rad_s = math.radians(pendiente(parejo))
        en_ruedas = [v for t, v in ruedas if t0 <= t <= t1]
        primer_movimiento = next((t for t, a in muestras if a >= 2.0), None)
        return {
            'pedida': abs(w),
            'sentido': 'izq' if w > 0 else 'der',
            'imu': imu_rad_s,
            'ruedas': statistics.median(en_ruedas) if en_ruedas else float('nan'),
            'se_paso': final - self.angulo if not motivo else float('nan'),
            'tarda_arrancar': (primer_movimiento - inicio) if primer_movimiento else float('nan'),
            'segundos': hora_freno - inicio,
            'motivo': motivo,
        }


class Salir(Exception):
    """Salir temprano (falta algo) pasando igual por el cierre ordenado."""


def esperar(condicion, segundos, que):
    """Espera hasta que condicion() sea True. En la Jetson, con muchos nodos, ROS tarda
    varios segundos en conectar un nodo nuevo con los demas: 1 s no alcanzaba (04/12)."""
    fin = time.monotonic() + segundos
    print('Esperando %s...' % que, flush=True)
    while not condicion() and time.monotonic() < fin:
        time.sleep(0.1)
    return condicion()


def main():
    rclpy.init()
    nodo = MedirGiro()
    ejecutor = SingleThreadedExecutor()      # escucha los topics en otro hilo
    ejecutor.add_node(nodo)
    hilo = threading.Thread(target=ejecutor.spin, daemon=True)
    hilo.start()
    resultados = []
    try:
        print('\n=== Giro pedido contra giro real con la IMU (PROVISORIO) ===')
        print('Velocidades %s rad/s, %.0f grados cada giro, izquierda y derecha.'
              % (nodo.giros, nodo.angulo))
        esperar(lambda: nodo.modo is not None and nodo.hora_imu is not None and nodo.imu_estado is not None,
                ESPERA_S, 'el modo del selector y la IMU')
        if nodo.modo is None:
            print('!! No recibo modo_actual: esta andando el selector? (jetson_stack.sh status). Salgo.')
            raise Salir
        if nodo.modo != 'manual':
            print('!! El selector dice modo "%s": tiene que estar en MANUAL. Salgo.' % nodo.modo)
            raise Salir
        if nodo.hora_imu is None:
            print('!! No llega /imu/angulo: esta prendida y conectada la ESP32? Salgo.')
            raise Salir
        if nodo.imu_estado != 'LISTA':
            print('!! La IMU dice "%s" (no LISTA): las medidas pueden salir mal.' % nodo.imu_estado)
        input('Robot con espacio para girar. Enter para empezar (Ctrl+C corta)...')
        for w in nodo.giros:
            for signo in (1.0, -1.0):
                print('\n> %.2f rad/s hacia la %s...' % (w, 'izquierda' if signo > 0 else 'derecha'))
                r = nodo.un_giro(signo * w)
                if r['motivo']:
                    print('  !! %s' % r['motivo'])
                print('  IMU %.2f rad/s (%.0f grados/s), ruedas %.2f rad/s, se paso %+.0f grados'
                      % (r['imu'], math.degrees(r['imu']), r['ruedas'], r['se_paso']))
                resultados.append(r)
                time.sleep(PAUSA_S)
    except Salir:
        pass
    except (KeyboardInterrupt, EOFError):
        print('\nCortado.')
    finally:
        nodo.orden = 0.0
        nodo.mandando = True
        for _ in range(5):     # unas cuantas ordenes en 0 para que frene seguro
            nodo.mandar()
            time.sleep(0.05)
        nodo.mandando = False

    if resultados:
        print('\npedida  sentido   IMU real   ruedas   real/pedida  se paso  tarda en arrancar')
        for r in resultados:
            print('  %4.2f    %-4s     %5.2f     %5.2f      %5.2f      %+4.0f°      %4.2f s  %s'
                  % (r['pedida'], r['sentido'], r['imu'], r['ruedas'], r['imu'] / r['pedida'],
                     r['se_paso'], r['tarda_arrancar'], '(!)' if r['motivo'] else ''))
        print('rad/s. "real/pedida" < 1: gira mas lento de lo pedido (patina); > 1: mas rapido.')
        print('"se paso": grados de mas por inercia despues de mandar 0, sin corregir.')
    ejecutor.shutdown()     # primero se frena el hilo que escucha, despues se cierra ROS
    hilo.join(timeout=2.0)
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
