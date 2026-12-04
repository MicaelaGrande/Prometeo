#!/usr/bin/env python3
"""PROVISORIO (04/12/2026): mide el factor de los encoders contra una cinta en el piso.

Para que sirve: la navegacion calcula cuanto avanzo sumando velocidad_ruedas x tiempo
(conductor.py, _medir_avance). En las grabaciones del 03/12 los encoders parecian contar
~15 % de mas, pero con mucha dispersion. Este script lo mide bien: el robot avanza hasta
que los encoders suman 100 cm, frena, y vos medis con la cinta cuanto avanzo de verdad.
  factor = cm de la cinta / cm de los encoders
Ese factor es el que iria en partida.yaml (escala_encoders) para corregir la distancia.
De paso compara la velocidad pedida con la que miden las ruedas.

Cuando ya tengamos el factor se puede BORRAR: este archivo y su linea en
my_robot_bringup/CMakeLists.txt (install PROGRAMS ... scripts/medir_avance.py).

Como usarlo (en la Jetson, con el robot prendido):
  1. Panel en MANUAL y sin tocar el teclado/joystick mientras corre (manda por el mismo
     canal que el panel: cmd_vel_manual).
  2. ros2 run my_robot_bringup medir_avance.py
     Opciones: --ros-args -p velocidad:=0.2 -p distancia_cm:=100.0 -p vueltas:=4
  3. Por cada vuelta: pone el robot derecho en la marca, Enter, espera que frene, mide
     con la cinta (desde la marca hasta el mismo punto del robot) y escribi los cm.

Seguridad: frena si el frente mide menos de frente_min_cm, si dejan de llegar los
encoders, o si tarda demasiado. Ctrl+C manda velocidad 0 antes de salir. Igual, la ESP32
frena sola si pasan 300 ms sin ordenes.
"""
import statistics
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray, String

HZ = 20.0                 # ordenes por segundo (la ESP32 frena si pasan 300 ms sin ordenes)
DT_MAX_S = 0.3            # entre dos mensajes de ruedas: mas que esto es un corte, no se suma
SIN_RUEDAS_S = 1.0        # sin mensajes de ruedas por esto: frena y descarta la vuelta
INERCIA_S = 1.5           # despues de mandar 0 sigue sumando: el robot sigue de largo
ARRANQUE_S = 1.0          # la velocidad "de crucero" se mide despues de esto
ESPERA_S = 10.0           # al arrancar, cuanto espera el modo y los datos del robot


class MedirAvance(Node):
    def __init__(self):
        super().__init__('medir_avance_provisorio')
        self.declare_parameter('velocidad', 0.20)        # m/s pedidos
        self.declare_parameter('distancia_cm', 100.0)    # frena cuando los encoders suman esto
        self.declare_parameter('vueltas', 4)
        self.declare_parameter('frente_min_cm', 15.0)    # pared mas cerca que esto: frena
        self.declare_parameter('ns', '/prometeo')
        self.v = float(self.get_parameter('velocidad').value)
        self.distancia = float(self.get_parameter('distancia_cm').value)
        self.vueltas = int(self.get_parameter('vueltas').value)
        self.frente_min = float(self.get_parameter('frente_min_cm').value)
        ns = self.get_parameter('ns').value

        self.pub = self.create_publisher(Twist, ns + '/cmd_vel_manual', 10)
        self.create_subscription(Float32MultiArray, ns + '/velocidad_ruedas', self.al_medir_ruedas,
                                 qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray, ns + '/distancias', self.al_medir_distancias,
                                 qos_profile_sensor_data)
        modo_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, ns + '/modo_actual', self.al_cambiar_modo, modo_qos)
        self.create_timer(1.0 / HZ, self.mandar)

        self.lock = threading.Lock()
        self.modo = None
        self.frente = None
        self.orden = 0.0            # lo que se manda a cmd_vel_manual (m/s)
        self.mandando = False       # False: no publica nada (no le pisa el canal al panel)
        self.sumado_cm = 0.0        # encoders sumados en la vuelta actual
        self.hora_ruedas = None     # hora del ultimo mensaje de ruedas
        self.velocidades = []       # (hora, m/s medidos) de la vuelta actual

    # --- lo que llega del robot ----------------------------------------------------
    def al_cambiar_modo(self, m):
        self.modo = m.data

    def al_medir_distancias(self, m):
        if len(m.data) >= 3:
            self.frente = m.data[2]          # orden: [izq, der, frente] en cm

    def al_medir_ruedas(self, m):
        # [izq m/s, der m/s, rpm izq, rpm der]: suma igual que la navegacion (conductor.py)
        if len(m.data) < 2:
            return
        ahora = time.monotonic()
        v = (m.data[0] + m.data[1]) / 2
        with self.lock:
            if self.hora_ruedas is not None:
                dt = ahora - self.hora_ruedas
                if dt <= DT_MAX_S:
                    self.sumado_cm += v * dt * 100
            self.hora_ruedas = ahora
            self.velocidades.append((ahora, v))

    def mandar(self):
        if not self.mandando:
            return
        t = Twist()
        t.linear.x = self.orden
        self.pub.publish(t)

    def parar(self):
        self.orden = 0.0

    # --- una vuelta ----------------------------------------------------------------
    def una_vuelta(self):
        """Avanza hasta que los encoders suman distancia_cm. Devuelve un dict o None."""
        with self.lock:
            self.sumado_cm = 0.0
            self.hora_ruedas = None
            self.velocidades = []
        inicio = time.monotonic()
        tiempo_max = self.distancia / (self.v * 100) * 3 + 3
        self.orden = self.v
        self.mandando = True
        motivo = None
        while True:
            time.sleep(0.02)
            ahora = time.monotonic()
            with self.lock:
                sumado = self.sumado_cm
                hora_ruedas = self.hora_ruedas
            if sumado >= self.distancia:
                break
            if self.frente is not None and 0 < self.frente < self.frente_min:
                motivo = 'pared adelante a %.0f cm' % self.frente
                break
            if ahora - (hora_ruedas or inicio) > SIN_RUEDAS_S:
                motivo = 'no llegan los encoders'
                break
            if ahora - inicio > tiempo_max:
                motivo = 'tardo demasiado (%.0f s)' % tiempo_max
                break
        hora_freno = time.monotonic()
        with self.lock:
            al_frenar = self.sumado_cm
        self.parar()
        time.sleep(INERCIA_S)             # sigue mandando 0 y sumando lo que sigue de largo
        self.mandando = False
        with self.lock:
            total = self.sumado_cm
            crucero = [v for h, v in self.velocidades if inicio + ARRANQUE_S <= h <= hora_freno]
        if motivo:
            print('  !! Vuelta descartada: %s (encoders sumaron %.1f cm)' % (motivo, total))
            return None
        return {
            'al_frenar': al_frenar,
            'total': total,
            'vel_medida': statistics.median(crucero) if crucero else float('nan'),
            'segundos': hora_freno - inicio,
        }


def pedir_numero(texto):
    while True:
        r = input(texto).strip().replace(',', '.')
        if r == '':
            return None
        try:
            return float(r)
        except ValueError:
            print('  Escribi un numero (ej. 87.5) o Enter para descartar la vuelta')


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
    nodo = MedirAvance()
    ejecutor = SingleThreadedExecutor()      # escucha los topics en otro hilo
    ejecutor.add_node(nodo)
    hilo = threading.Thread(target=ejecutor.spin, daemon=True)
    hilo.start()
    resultados = []
    try:
        print('\n=== Medir el factor de los encoders (PROVISORIO) ===')
        print('Velocidad %.2f m/s, frena cuando los encoders suman %.0f cm, %d vueltas.'
              % (nodo.v, nodo.distancia, nodo.vueltas))
        esperar(lambda: nodo.modo is not None and nodo.hora_ruedas is not None, ESPERA_S,
                'el modo del selector y los encoders')
        if nodo.modo is None:
            print('!! No recibo modo_actual: esta andando el selector? (jetson_stack.sh status). Salgo.')
            raise Salir
        if nodo.modo != 'manual':
            print('!! El selector dice modo "%s": tiene que estar en MANUAL. Salgo.' % nodo.modo)
            raise Salir
        if nodo.hora_ruedas is None:
            print('!! No llegan datos de velocidad_ruedas: esta prendida y conectada la ESP32? Salgo.')
            raise Salir
        for n in range(1, nodo.vueltas + 1):
            input('\nVuelta %d: pone el robot DERECHO en la marca y apreta Enter...' % n)
            r = nodo.una_vuelta()
            if r is None:
                continue
            print('  Encoders: %.1f cm al frenar, %.1f cm con lo que siguio de largo. Vel. medida %.2f m/s'
                  % (r['al_frenar'], r['total'], r['vel_medida']))
            cinta = pedir_numero('  Cuantos cm avanzo segun la cinta? (Enter = descartar): ')
            if cinta is None:
                continue
            r['cinta'] = cinta
            r['factor'] = cinta / r['total'] if r['total'] > 0 else float('nan')
            resultados.append(r)
    except Salir:
        pass
    except (KeyboardInterrupt, EOFError):
        print('\nCortado.')
    finally:
        nodo.parar()
        nodo.mandando = True
        for _ in range(5):     # unas cuantas ordenes en 0 para que frene seguro
            nodo.mandar()
            time.sleep(0.05)
        nodo.mandando = False

    if resultados:
        print('\nvuelta  encoders  cinta   factor   vel.pedida  vel.medida')
        for i, r in enumerate(resultados, 1):
            print('  %2d    %6.1f   %6.1f   %5.3f     %4.2f        %4.2f'
                  % (i, r['total'], r['cinta'], r['factor'], nodo.v, r['vel_medida']))
        factores = [r['factor'] for r in resultados]
        print('\nfactor promedio: %.3f  (min %.3f, max %.3f, %d vueltas)'
              % (statistics.mean(factores), min(factores), max(factores), len(factores)))
        print('-> encoders cuentan %.0f %% %s'
              % (abs(1 - statistics.mean(factores)) * 100,
                 'de MAS' if statistics.mean(factores) < 1 else 'de MENOS'))
        vel = [r['vel_medida'] for r in resultados if r['vel_medida'] == r['vel_medida']]
        if vel:
            print('velocidad: pedida %.2f m/s, medida por las ruedas %.2f m/s, real ~%.2f m/s (con el factor)'
                  % (nodo.v, statistics.mean(vel), statistics.mean(vel) * statistics.mean(factores)))
    ejecutor.shutdown()     # primero se frena el hilo que escucha, despues se cierra ROS
    hilo.join(timeout=2.0)
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
