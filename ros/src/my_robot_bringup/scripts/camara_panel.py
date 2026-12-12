#!/usr/bin/env python3
"""Le pasa la imagen de la camara al panel de navegacion (T11). Funciona SIN INTERNET.

Escucha la imagen de vision, que ya trae dibujado lo que detecta (flechas, cubos,
zonas), y si vision no esta corriendo usa la imagen cruda de la camara. La achica y la
sirve como video MJPEG (una seguidilla de fotos JPEG) en:

    http://<ip-de-esta-compu>:8083/stream

El panel la muestra con un <img>, sin rosbridge: mandar fotos por rosbridge seria
muy pesado.

Tambien le pasa a la ESP32-CAM la orden del servo de la camara (el navegador no llega
directo a la placa: otra red / otra IP):

    http://<ip-de-esta-compu>:8083/servo?angulo=120   -> http://<ip-camara>:81/servo?angulo=120

La IP de la camara la sigue de /camara/ip_actual (la publica buscar_camara.py).
"""

import json
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String


class CamaraPanel(Node):

    def __init__(self):
        super().__init__('camara_panel')
        p = {nombre: self.declare_parameter(nombre, valor).value for nombre, valor in [
            ('topic_vision', '/vision/annotated'), ('topic_camara', '/camera/image_raw'),
            ('puerto', 8083), ('camara_ip', '192.168.4.1'), ('ancho', 480), ('fps', 15.0), ('calidad_jpeg', 70),
            ('topic_servo', '/prometeo/camara/cmd')]}
        self.p = p
        self.bridge = CvBridge()
        self.candado = threading.Lock()   # la imagen la escribe ROS y la lee el servidor web
        self.jpeg = None
        self.fuente = ''
        self.horas = deque(maxlen=30)     # cuando salio cada foto: de ahi sale los fps
        self.hay_foto = threading.Condition(self.candado)   # despierta a los que miran
        self.hora_vision = 0.0
        self.hora_ultima = 0.0

        # Las dos con "sensor data" (best effort) y con la normal: si no, segun quien
        # publique, alguna puede no llegar. Se procesan como mucho fps veces por segundo.
        for qos in (qos_profile_sensor_data, 10):
            self.create_subscription(Image, p['topic_vision'], self.imagen_vision, qos)
            self.create_subscription(Image, p['topic_camara'], self.imagen_camara, qos)

        self.ip_camara = p['camara_ip']
        self.create_subscription(String, '/camara/ip_actual', self.al_cambiar_ip, 10)
        # 11/12: el mover (acercarse al cubo) tambien mueve el servo, por camara/cmd. Se lo
        # pasa a la ESP32-CAM en otro hilo (el pedido http puede tardar) y gana el ultimo.
        self.servo_pedido = None
        self.servo_enviado = None
        self.servo_hay = threading.Event()
        self.create_subscription(Float32, p['topic_servo'], self.al_pedir_servo, 10)
        threading.Thread(target=self.mandar_servo_siempre, daemon=True).start()

        servidor = ThreadingHTTPServer(('0.0.0.0', p['puerto']), self.manejador())
        servidor.daemon_threads = True
        threading.Thread(target=servidor.serve_forever, daemon=True).start()
        self.get_logger().info(f'Camara del panel en http://localhost:{p["puerto"]}/stream')

    def al_cambiar_ip(self, mensaje):
        try:
            datos = json.loads(mensaje.data)
        except ValueError:
            return
        if datos.get('ip') and datos.get('conectada'):
            self.ip_camara = datos['ip']

    def al_pedir_servo(self, mensaje):
        angulo = max(0, min(180, int(round(mensaje.data))))
        if angulo != self.servo_enviado:
            self.servo_pedido = angulo
            self.servo_hay.set()

    def mandar_servo_siempre(self):
        while True:
            self.servo_hay.wait()
            self.servo_hay.clear()
            angulo = self.servo_pedido
            if angulo is not None and angulo != self.servo_enviado:
                codigo, _ = self.mover_servo(angulo)
                if codigo == 200:
                    self.servo_enviado = angulo
                    self.get_logger().info(f'Servo de la camara a {angulo} grados')

    def mover_servo(self, angulo):
        """Manda el angulo (0-180) al servo de la ESP32-CAM. Devuelve (codigo http, dict)."""
        url = f'http://{self.ip_camara}:81/servo'
        if angulo is not None:
            url += '?' + urllib.parse.urlencode({'angulo': angulo})
        try:
            with urllib.request.urlopen(url, timeout=2.0) as r:
                return 200, json.loads(r.read().decode())
        except (urllib.error.URLError, OSError, ValueError) as error:
            self.get_logger().warn(f'Servo de la camara ({url}): {error}', throttle_duration_sec=5.0)
            return 502, {'error': 'la camara no responde'}

    def imagen_vision(self, mensaje):
        self.hora_vision = time.monotonic()
        self.guardar(mensaje, 'vision')

    def imagen_camara(self, mensaje):
        if time.monotonic() - self.hora_vision < 1.0:
            return  # vision esta andando: mostrar la suya, que tiene los recuadros
        self.guardar(mensaje, 'camara')

    def guardar(self, mensaje, fuente):
        ahora = time.monotonic()
        if ahora - self.hora_ultima < 1.0 / self.p['fps']:
            return
        self.hora_ultima = ahora
        try:
            foto = self.bridge.imgmsg_to_cv2(mensaje, desired_encoding='bgr8')
        except Exception as error:  # noqa: BLE001 (una imagen rara no tiene que tirar el nodo)
            self.get_logger().warn(f'Imagen que no se pudo leer: {error}', throttle_duration_sec=5.0)
            return
        alto = int(foto.shape[0] * self.p['ancho'] / foto.shape[1])
        foto = cv2.resize(foto, (self.p['ancho'], alto))
        ok, jpeg = cv2.imencode('.jpg', foto, [cv2.IMWRITE_JPEG_QUALITY, self.p['calidad_jpeg']])
        if ok:
            with self.hay_foto:
                self.jpeg = jpeg.tobytes()
                self.fuente = fuente
                self.horas.append(time.monotonic())
                self.hay_foto.notify_all()

    def estado(self):
        """Para el panel: fps de verdad, hace cuanto llego la ultima foto y de donde sale."""
        with self.candado:
            horas = list(self.horas)
            fuente = self.fuente
        ahora = time.monotonic()
        edad = ahora - horas[-1] if horas else None
        fps = (len(horas) - 1) / (horas[-1] - horas[0]) if len(horas) > 1 and edad < 3.0 else 0.0
        return {'fps': round(fps, 1), 'edad_s': None if edad is None else round(edad, 2),
                'fuente': fuente}

    def manejador(self):
        nodo = self

        class Manejador(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass  # sin una linea por cada foto

            def do_GET(self):
                if self.path.startswith('/estado'):
                    cuerpo = json.dumps(nodo.estado()).encode()
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Access-Control-Allow-Origin', '*')   # el panel esta en otro puerto
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(cuerpo)))
                    self.end_headers()
                    self.wfile.write(cuerpo)
                    return
                if self.path.startswith('/servo'):
                    consulta = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
                    angulo = None
                    if 'angulo' in consulta:
                        try:
                            angulo = max(0, min(180, int(float(consulta['angulo'][0]))))
                        except ValueError:
                            self.send_error(400, 'angulo invalido')
                            return
                    codigo, cuerpo = nodo.mover_servo(angulo)
                    cuerpo = json.dumps(cuerpo).encode()
                    self.send_response(codigo)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(cuerpo)))
                    self.end_headers()
                    self.wfile.write(cuerpo)
                    return
                if not self.path.startswith('/stream'):
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=foto')
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                enviado = None
                try:
                    while True:
                        # Espera la foto nueva (sin dormir de mas: no suma demora). Si en 2 s
                        # no hay ninguna sigue de largo, para notar que se cerro la pagina.
                        with nodo.hay_foto:
                            nodo.hay_foto.wait_for(lambda: nodo.jpeg is not enviado, timeout=2.0)
                            jpeg = nodo.jpeg
                        if jpeg is not None and jpeg is not enviado:
                            self.wfile.write(b'--foto\r\nContent-Type: image/jpeg\r\n')
                            self.wfile.write(f'Content-Length: {len(jpeg)}\r\n\r\n'.encode())
                            self.wfile.write(jpeg + b'\r\n')
                            enviado = jpeg
                except OSError:
                    pass  # se cerro la pagina (o se cayo la conexion)

        return Manejador


def main():
    rclpy.init()
    nodo = CamaraPanel()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
