#!/usr/bin/env python3
"""PROVISORIO (09/12/2026): cuenta las lecturas fantasma de los ultrasonidos con el robot quieto.

Para que sirve: el sensor de frente a veces mide una pared que no esta (por ejemplo
60 -> 24 -> 60 cm). En las grabaciones del 08/12 pasaba con un costado cerca (~17 cm).
Sospecha: los tres sensores tienen UN solo cable de TRIG, disparan juntos y el frente
escucha el rebote de un costado (firmware/micro_ros/logica/sensores.c:104).
Este script lo comprueba: el robot NO se mueve, solo escucha /distancias un rato en
distintas situaciones (centrado, pegado a una pared, con los costados tapados) y al
final compara cuantas fantasmas hubo en cada una.

Cuando ya sepamos de donde salen se puede BORRAR: este archivo y su linea en
my_robot_bringup/CMakeLists.txt (install PROGRAMS ... scripts/medir_fantasmas.py).

Como usarlo (en la Jetson, con el robot prendido; no hace falta ningun modo):
  1. ros2 run my_robot_bringup medir_fantasmas.py
     Opciones: --ros-args -p segundos:=30.0
  2. Por cada prueba: acomoda el robot, escribi un nombre corto (por ejemplo
     "centrado", "pegado izq", "tapados") y Enter. Escucha 'segundos' sin moverse.
  3. Enter sin nombre termina y muestra la tabla comparando las pruebas.

Pruebas sugeridas (frente libre a mas de 1 m en todas):
  - centrado:       en el medio de un pasillo.
  - pegado:         a ~15 cm de una pared de costado.
  - tapados:        igual que "pegado", con los DOS sensores de costado tapados
                    (trapo o goma espuma) para que no emitan. Si las fantasmas
                    desaparecen, es el rebote de los costados.

Que cuenta:
  - fantasma: una lectura del frente que cae a menos del 60 % de la anterior Y de la
    siguiente (que miden 45 cm o mas). Un eco suelto que aparece y se va.
  - salto: una lectura del frente que se aleja mas de 10 cm y mas del 20 % de la
    mediana de las 5 que la rodean (incluye las fantasmas y el ruido que alterna).
"""
import statistics
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray

ESPERA_S = 10.0     # al arrancar, cuanto espera a que lleguen distancias
FANTASMA_FRACCION = 0.6
FANTASMA_VECINOS_MIN_CM = 45.0
SALTO_CM = 10.0
SALTO_FRACCION = 0.2


class Salir(Exception):
    pass


class MedirFantasmas(Node):
    def __init__(self):
        super().__init__('medir_fantasmas_provisorio')
        self.declare_parameter('segundos', 30.0)
        self.declare_parameter('ns', '/prometeo')
        self.segundos = float(self.get_parameter('segundos').value)
        ns = self.get_parameter('ns').value
        self.create_subscription(Float32MultiArray, ns + '/distancias', self.al_medir,
                                 qos_profile_sensor_data)
        self.lock = threading.Lock()
        self.grabando = False
        self.lecturas = []          # [izq, der, frente] en cm, de la prueba actual
        self.hora_ultima = None

    def al_medir(self, m):
        if len(m.data) < 3:
            return
        with self.lock:
            self.hora_ultima = time.monotonic()
            if self.grabando:
                self.lecturas.append([float(v) for v in m.data[:3]])

    def una_prueba(self):
        with self.lock:
            self.lecturas = []
            self.grabando = True
        fin = time.monotonic() + self.segundos
        while time.monotonic() < fin:
            time.sleep(0.5)
            print('\r  escuchando... %2.0f s' % max(0.0, fin - time.monotonic()), end='', flush=True)
        with self.lock:
            self.grabando = False
            lecturas = list(self.lecturas)
        print()
        return analizar(lecturas)


def analizar(lecturas):
    """Cuenta fantasmas y saltos del frente. Ignora lecturas sin dato (negativas)."""
    validas = [lec for lec in lecturas if min(lec) >= 0]
    frente = [lec[2] for lec in validas]
    fantasmas = []
    for i in range(1, len(frente) - 1):
        antes, ahora, despues = frente[i - 1], frente[i], frente[i + 1]
        vecino = min(antes, despues)
        if vecino >= FANTASMA_VECINOS_MIN_CM and ahora < FANTASMA_FRACCION * vecino:
            fantasmas.append((antes, ahora, despues, validas[i][0], validas[i][1]))
    saltos = 0
    for i in range(2, len(frente) - 2):
        ventana = frente[i - 2:i + 3]
        med = statistics.median(ventana)
        diferencia = abs(frente[i] - med)
        if diferencia > SALTO_CM and diferencia > SALTO_FRACCION * med:
            saltos += 1
    return {
        'lecturas': len(validas),
        'sin_dato': len(lecturas) - len(validas),
        'fantasmas': fantasmas,
        'saltos': saltos,
        'frente': statistics.median(frente) if frente else float('nan'),
        'izq': statistics.median(lec[0] for lec in validas) if validas else float('nan'),
        'der': statistics.median(lec[1] for lec in validas) if validas else float('nan'),
    }


def main():
    rclpy.init()
    nodo = MedirFantasmas()
    ejecutor = SingleThreadedExecutor()
    ejecutor.add_node(nodo)
    hilo = threading.Thread(target=ejecutor.spin, daemon=True)
    hilo.start()
    resultados = []
    try:
        print('Esperando /distancias (hasta %.0f s)...' % ESPERA_S)
        limite = time.monotonic() + ESPERA_S
        while nodo.hora_ultima is None and time.monotonic() < limite:
            time.sleep(0.2)
        if nodo.hora_ultima is None:
            print('!! No llegan distancias: esta prendida y conectada la ESP32? Salgo.')
            raise Salir
        print('El robot NO se mueve. Frente libre a mas de 1 m en todas las pruebas.')
        while True:
            nombre = input('\nNombre de la prueba (Enter vacio = terminar): ').strip()
            if not nombre:
                break
            r = nodo.una_prueba()
            r['nombre'] = nombre
            resultados.append(r)
            print('  %d lecturas (%d sin dato). Frente %.0f, izq %.0f, der %.0f cm (medianas)'
                  % (r['lecturas'], r['sin_dato'], r['frente'], r['izq'], r['der']))
            print('  fantasmas: %d   saltos: %d' % (len(r['fantasmas']), r['saltos']))
            for antes, ahora, despues, izq, der in r['fantasmas'][:5]:
                print('    frente %.0f -> %.0f -> %.0f   (izq %.0f, der %.0f)'
                      % (antes, ahora, despues, izq, der))
    except Salir:
        pass
    except (KeyboardInterrupt, EOFError):
        print('\nCortado.')

    if resultados:
        print('\nprueba              lecturas  frente  izq  der  fantasmas  cada 100  saltos  cada 100')
        for r in resultados:
            n = max(r['lecturas'], 1)
            print('%-18s  %8d  %6.0f  %3.0f  %3.0f  %9d  %8.1f  %6d  %8.1f'
                  % (r['nombre'][:18], r['lecturas'], r['frente'], r['izq'], r['der'],
                     len(r['fantasmas']), 100 * len(r['fantasmas']) / n,
                     r['saltos'], 100 * r['saltos'] / n))
    ejecutor.shutdown()
    hilo.join(timeout=2.0)
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
