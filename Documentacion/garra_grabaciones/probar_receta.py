#!/usr/bin/env python3
"""Prueba a mano de la receta del agarre en el robot (sin Decision).

Mira el cubo con la camara, calcula la receta, muestra que va a hacer y, SOLO
si apretas Enter, le manda las ordenes al brazo por /prometeo/brazo/cmd.

Antes de correrlo:
- el robot quieto frente al cubo (como queda al frenar para agarrar);
- el brazo en REPOSO [100, 18, 4, 40] (la secuencia arranca de ahi);
- nadie mueve el brazo desde el panel mientras corre;
- vision corriendo (/vision/detections) y el workspace con source
  (necesita huggin_vision_msgs).

Uso (en la Jetson, desde esta carpeta):
    python3 probar_receta.py --color red            # con la camara
    python3 probar_receta.py --x 0.15 --y 0.09      # sin camara: cubo a mano
    python3 probar_receta.py --color red --sin-mover   # solo muestra, no mueve

Ctrl+C durante el movimiento: deja de mandar ordenes (el brazo termina el
pasito de 5 grados que estaba haciendo y se queda ahi).

PROVISORIO (11/12/2026), para probar la receta antes de la competencia.
"""
import argparse
import math
import os
import statistics
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import receta_agarre as receta  # noqa: E402

BRAZO_TOPIC = '/prometeo/brazo/cmd'
CAMARA_TOPIC = '/prometeo/camara/cmd'
DETECCIONES_TOPIC = '/vision/detections'

CONF_MIN = 0.8
Z_SOPORTE = (0.08, 0.16)     # centro del cubo en el soporte de 11 cm
DISPERSION_MAX = 0.01        # m: si las detecciones varian mas, no confiar


def parsear():
    ap = argparse.ArgumentParser(description='Prueba de la receta del agarre')
    ap.add_argument('--color', choices=['red', 'green', 'blue'],
                    help='color del cubo a buscar con la camara')
    ap.add_argument('--x', type=float, help='cubo a mano: x adelante (m)')
    ap.add_argument('--y', type=float, help='cubo a mano: y izquierda (m)')
    ap.add_argument('--muestras', type=int, default=10,
                    help='detecciones a promediar (default 10)')
    ap.add_argument('--quieto', type=float, default=0.5,
                    help='segundos con el servo de la camara quieto antes de medir')
    ap.add_argument('--espera', type=float, default=10.0,
                    help='segundos maximos esperando detecciones')
    ap.add_argument('--paso', type=float, default=receta.PASO_GRADOS,
                    help='grados maximos por orden (default %(default)s)')
    ap.add_argument('--intervalo', type=float, default=receta.INTERVALO_S,
                    help='segundos entre ordenes (default %(default)s)')
    ap.add_argument('--sin-mover', action='store_true',
                    help='solo mostrar lo que haria, no mandar nada al brazo')
    a = ap.parse_args()
    if (a.x is None) != (a.y is None):
        ap.error('--x y --y van juntos')
    if a.x is None and a.color is None:
        ap.error('falta --color (con camara) o --x/--y (cubo a mano)')
    return a


class Prueba:
    """Nodo ROS: escucha camara y servo, publica en el brazo."""

    def __init__(self, args):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import Float32, Float32MultiArray
        self.rclpy = rclpy
        self.Float32MultiArray = Float32MultiArray
        rclpy.init()
        self.nodo = rclpy.create_node('probar_receta')
        self.args = args
        self.lock = threading.Lock()
        self.detecciones = []          # (t, x, y, z, conf)
        self.frame = None
        self.pan = None
        self.t_pan = time.monotonic()  # ultima vez que cambio el servo
        self.pub = self.nodo.create_publisher(Float32MultiArray, BRAZO_TOPIC, 10)
        self.nodo.create_subscription(Float32, CAMARA_TOPIC, self._pan, 10)
        if args.color:
            from huggin_vision_msgs.msg import DetectionArray
            self.nodo.create_subscription(DetectionArray, DETECCIONES_TOPIC,
                                          self._det, 10)
        self.ejecutor = SingleThreadedExecutor()
        self.ejecutor.add_node(self.nodo)
        threading.Thread(target=self.ejecutor.spin, daemon=True).start()

    def _pan(self, msg):
        with self.lock:
            if self.pan is None or abs(msg.data - self.pan) > 0.5:
                self.t_pan = time.monotonic()
            self.pan = msg.data

    def _det(self, msg):
        ahora = time.monotonic()
        with self.lock:
            self.frame = msg.header.frame_id
            for d in msg.detections:
                if d.kind != 'cube' or d.color != self.args.color:
                    continue
                p = d.pose.position
                self.detecciones.append((ahora, p.x, p.y, p.z, d.confidence))
            self.detecciones = self.detecciones[-200:]

    def medir_cubo(self):
        """(x, y) promedio del cubo con el servo quieto, o None con el motivo."""
        a = self.args
        fin = time.monotonic() + a.espera
        while time.monotonic() < fin:
            time.sleep(0.1)
            with self.lock:
                desde = self.t_pan + a.quieto
                buenas = [d for d in self.detecciones
                          if d[0] >= desde and d[4] >= CONF_MIN
                          and Z_SOPORTE[0] <= d[3] <= Z_SOPORTE[1]]
            if len(buenas) >= a.muestras:
                buenas = buenas[-a.muestras:]
                xs = [d[1] for d in buenas]
                ys = [d[2] for d in buenas]
                if (statistics.pstdev(xs) > DISPERSION_MAX
                        or statistics.pstdev(ys) > DISPERSION_MAX):
                    return None, ('las detecciones varian mas de 1 cm '
                                  '(x %.3f±%.3f, y %.3f±%.3f): no confio' % (
                                      statistics.mean(xs), statistics.pstdev(xs),
                                      statistics.mean(ys), statistics.pstdev(ys)))
                if self.frame and self.frame != 'base_footprint':
                    print('AVISO: las detecciones vienen en %s, no en base_footprint'
                          % self.frame)
                return (statistics.mean(xs), statistics.mean(ys)), None
        with self.lock:
            total = len([d for d in self.detecciones if d[0] >= self.t_pan])
        return None, ('en %.0f s no junte %d detecciones confiables del cubo %s '
                      'con el servo quieto (llegaron %d del color)' % (
                          a.espera, a.muestras, a.color, total))

    def cubo_sigue_ahi(self, x, y, segundos=2.0):
        """True si la camara sigue viendo el cubo donde estaba."""
        t0 = time.monotonic()
        time.sleep(segundos)
        with self.lock:
            cerca = [d for d in self.detecciones if d[0] >= t0
                     and d[4] >= CONF_MIN
                     and math.hypot(d[1] - x, d[2] - y) < 0.03]
        return len(cerca) >= 3

    def mandar(self, poses, intervalo):
        for i, p in enumerate(poses, start=1):
            msg = self.Float32MultiArray()
            msg.data = [float(v) for v in p]
            self.pub.publish(msg)
            print('\r  orden %2d/%d  %s   ' % (i, len(poses), p), end='', flush=True)
            time.sleep(intervalo)
        print()

    def cerrar(self):
        self.ejecutor.shutdown()
        self.nodo.destroy_node()
        self.rclpy.shutdown()


def main():
    a = parsear()
    prueba = None
    if not (a.sin_mover and a.x is not None):
        prueba = Prueba(a)
    try:
        if a.x is not None:
            x, y = a.x, a.y
            print('Cubo puesto a mano: x %.3f  y %+.3f' % (x, y))
        else:
            print('Midiendo el cubo %s (servo quieto %.1f s, %d muestras)...'
                  % (a.color, a.quieto, a.muestras))
            cubo, motivo = prueba.medir_cubo()
            if cubo is None:
                print('NO MUEVO:', motivo)
                return 1
            x, y = cubo
            print('Cubo %s: x %.3f  y %+.3f  (ángulo %+.0f°)' % (
                a.color, x, y, receta.angulo_al_cubo(x, y)))

        angulos = receta.angulos_agarre(x, y)
        if angulos is None:
            print('NO MUEVO: el cubo está a %.2f m; la receta solo sirve entre '
                  '%.2f y %.2f m. Acercar/alejar el robot o pasar a manual.'
                  % (x, receta.X_MIN, receta.X_MAX))
            return 1
        poses = receta.secuencia_agarre(x, y, paso=a.paso)
        print('Receta: base %d, hombro %d, codo %d' % angulos)
        print('Secuencia: %d órdenes, una cada %.2f s (~%.0f s). '
              'Abre bajando, cierra abajo, sube a reposo.'
              % (len(poses), a.intervalo, len(poses) * a.intervalo))
        if a.sin_mover:
            for p in poses:
                print('  ', p)
            print('(--sin-mover: no mandé nada)')
            return 0

        print()
        print('¿El brazo está en REPOSO %s y nadie usa el panel?' % list(receta.REPOSO))
        try:
            r = input('Enter = MOVER, cualquier otra cosa + Enter = cancelar: ')
        except EOFError:
            r = 'no'
        if r.strip():
            print('Cancelado, no mandé nada.')
            return 0
        try:
            prueba.mandar(poses, a.intervalo)
        except KeyboardInterrupt:
            print('\nCORTADO: dejé de mandar órdenes.')
            return 1
        print('Listo: el brazo volvió a reposo.')

        if a.color:
            if prueba.cubo_sigue_ahi(x, y):
                print('La cámara SIGUE viendo el cubo en el soporte: parece que NO lo agarró.')
            else:
                print('La cámara ya no ve el cubo en el soporte: parece que lo agarró.')
        return 0
    finally:
        if prueba is not None:
            prueba.cerrar()


if __name__ == '__main__':
    sys.exit(main())
