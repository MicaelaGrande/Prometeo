# Nodo mover (parte 5b del mover nuevo, 2026-12-01): atiende la accion /mover y
# mueve el robot por el laberinto. Reescrito de cero.
#
# Este nodo son solo "cables": traduce lo que llega de ROS para el Conductor
# (conductor.py, la logica, probada sin robot) y publica lo que el Conductor pide.
# Quien decide hacia donde ir es Decision (flechas) o Exploracion (sin flechas).
#
# Escucha:
#   distancias (Float32MultiArray: izquierda, derecha, frente en cm)   la placa
#   imu/angulo (Float32, grados) e imu/estado (String JSON)             la placa
#   velocidad_ruedas (Float32MultiArray: izq m/s, der m/s, rpm izq, rpm der) la placa
#     (best effort como distancias; se usan solo las dos primeras)
#   estado_motores (String) la placa: si freno los motores, el atascado no cuenta
#   /vision/detections (DetectionArray)                                  vision
#   /navegacion/lugar (Lugar)                                            el detector
#   modo_actual (String: la llave MANUAL / AUTO / TERMINADO)             el selector
#   /navegacion/poner_posicion (Odometry)                                mapeo, en la largada
#   accion mover (Mover)                                                 Decision / Exploracion
# Publica:
#   cmd_vel_auto (Twist): la orden a las ruedas (pasa por la llave)
#   odom_laberinto (Odometry): la posicion de laberinto (detector y mapeo)
#   /navegacion/reiniciar_detector, /navegacion/mirar_alrededor (Empty)
#   /navegacion/salida_tomada (String), /navegacion/lugar (CALLEJON si quedo trabado)
#   navegacion/aviso (String): avisos para el panel
#   navegacion/estado_mover (String JSON {etapa, paso, angulo_con}): en que paso esta, para el panel
#   feedback de la accion cada periodo_latido_s ("sigo vivo"), por si Decision lo usa.
# Un pedido nuevo mientras trabaja cancela el anterior (contesta CANCELADA) y atiende
# el nuevo.
#
# Todos los valores salen de my_robot_bringup/config/partida.yaml y robot.yaml. Sin
# valores por defecto: si falta uno, el nodo no arranca y dice cual.

import json
import math
import threading
import traceback
import time

import rclpy
from geometry_msgs.msg import Twist
from huggin_vision_msgs.msg import DetectionArray
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Empty, Float32, Float32MultiArray, String

from prometeo_interfaces.action import Mover
from prometeo_interfaces.msg import Lugar

from prometeo_navigation.acercar import Garra, ParametrosAcercar
from prometeo_navigation.bandeja import ParametrosBandeja
from prometeo_navigation.acomodar import ParametrosAcomodo
from prometeo_navigation.avanzar import ParametrosAvance
from prometeo_navigation.conductor import (
    AVISAR_CALLEJON, AVISO, PEDIR_MIRAR, REINICIAR_DETECTOR, RESULTADO, SALIDA_TOMADA,
    SERVO_CAMARA, Conductor, Entrada)
from prometeo_navigation.conexion import AnguloTrasReinicio, VigiaConexion
from prometeo_navigation.detector_lugares import orientacion_de
from prometeo_navigation.giro import ParametrosGiro
from prometeo_navigation.lugares import distancia_a_lectura
from prometeo_navigation.maniobras import Geometria
from prometeo_navigation.modos import AUTO, TERMINADO

IMU_LISTA = 'LISTA'
FRENOS_DE_LA_PLACA = ('FAILSAFE', 'FRENO', 'ESPERANDO')   # textos de estado_motores

# Los valores que lee (de partida.yaml y robot.yaml), con su tipo
ENTEROS = (
    'max_correcciones', 'max_despegues', 'max_sacudidas', 'lecturas_mediana', 'lecturas_parar',
    'max_recentrados', 'lecturas_ancho', 'max_intentos_atascado', 'lecturas_cubo',
    'max_alineaciones', 'max_busquedas', 'reintentos_giro', 'max_contradicciones')
DECIMALES = (
    'corre_giro_izq_cm', 'corre_giro_der_cm',
    # robot.yaml
    'robot_largo_cm', 'robot_ancho_cm', 'sensor_frente_adelante_cm',
    'sensor_costado_al_costado_cm', 'sensor_costado_adelante_cm', 'garra_al_costado_cm',
    'garra_adelante_cm', 'garra_tolerancia_cm', 'separacion_efectiva_cm',
    # partida.yaml: el nodo
    'frecuencia_hz', 'edad_max_sensores_s', 'periodo_latido_s', 'periodo_estado_s', 'desvio_max_cardinal_grados',
    'conexion_espera_s', 'espera_imu_calibrando_s', 'imu_congelada_s', 'imu_congelada_ruedas', 'conexion_hueco_max_s', 'conexion_parejo_s',
    # giro
    'tolerancia_giro_grados', 'tolerancia_aceptable_grados', 'espera_quieto_s', 'factor_suave',
    'ganancia_giro', 'giro_min', 'giro_max', 'margen_media_vuelta_grados',
    'sin_moverse_grados', 'sin_moverse_s', 'despegue_cm', 'velocidad_despegue',
    'tiempo_max_despegue_s', 'sacudida_grados', 'tiempo_max_giro_s', 'anticipo_giro_grados',
    # acomodarse
    'tolerancia_acomodo_cm', 'velocidad_acomodo', 'velocidad_acomodo_min',
    'paso_velocidad_acomodo', 'ganancia_acomodo', 'sin_moverse_acomodo_s',
    'tiempo_max_acomodo_s', 'distancia_parar_cm', 'costado_minimo_cm', 'margen_giro_cm',
    'angulo_recentrar_grados', 'umbral_abierto_sin_ancho_cm',
    'frenado_acomodo_cm', 'espera_quieto_max_acomodo_s',
    # avanzar
    'velocidad_avance', 'velocidad_avance_min', 'rampa_avance_s', 'frenar_sin_ancho_cm',
    'pared_max_firmware_cm',
    'ganancia_seguir', 'ganancia_seguir_d', 'giro_max_seguir', 'variacion_ancho_cm',
    'frente_testigo_max_cm', 'tramo_testigo_cm', 'tolerancia_testigo', 'correccion_max_testigo_cm', 'ventana_atascado_s',
    'movimiento_minimo_cm', 'encoders_seguro_cm', 'despegue_avance_cm', 'costado_max_pasillo_cm',
    'salto_ancho_cm', 'frente_pegado_cm', 'segundos_pegado', 'segundos_frenado',
    'ganancia_rumbo', 'giro_max_rumbo', 'centrado_grados_por_cm', 'centrado_max_grados',
    'centrado_zona_muerta_cm', 'parar_avance_cm', 'parar_venia_cm', 'parar_venia_s', 'espera_mirar_s',
    # acercarse
    'velocidad_acercarse', 'velocidad_acercarse_min', 'velocidad_a_ciegas', 'ganancia_centrar',
    'giro_max_acercarse', 'angulo_max_avanzando_grados', 'frenar_desde_cm',
    'distancia_para_alinear_cm', 'confianza_cubo', 'tiempo_sin_ver_s', 'max_a_ciegas_cm',
    'giro_busqueda_grados', 'retroceso_busqueda_cm', 'velocidad_retroceso',
    'radio_cilindro_cm', 'margen_cilindro_cm', 'tolerancia_testigo_cm', 'giro_garra_grados',
    'frente_parar_cubo_cm', 'sin_ver_cerca_s', 'arrimar_cm', 'arrimar_final_cm', 'hasta_el_frente_max_cm', 'giro_max_cerca_acercarse',
    'frente_medir_cubo_cm', 'distancia_final_cubo_cm',
    'velocidad_vuelta',
    # partida.yaml: acercarse a la bandeja (11/12, bandeja.py)
    'bandeja_velocidad', 'bandeja_velocidad_cerca', 'bandeja_cerca_cm', 'bandeja_confianza',
    'bandeja_tiempo_sin_ver_s', 'bandeja_frente_pegado_cm', 'bandeja_extra_cm',
    'bandeja_max_derecho_cm', 'bandeja_quieto_s', 'bandeja_retroceso_cm')


class NodoMover(Node):

    def __init__(self):
        super().__init__('mover')
        v = self.leer_valores()
        self.v = v
        self.conductor = self.armar_conductor(v)
        self.conductor.velocidad_vuelta = v['velocidad_vuelta']
        self.lock = threading.Lock()
        self.resultados = {}           # id del pedido -> resultado (lo deja el conductor)

        # Lo ultimo que llego de cada sensor, con la hora
        self.distancias = (None, None)  # ((izq, der, frente), hora)
        self.imu = (None, None)          # (grados, hora)
        self.imu_lista = False
        self.ruedas = (None, None)       # ((izq, der), hora)
        self.frenado_hora = None         # ultima vez que la placa dijo que freno los motores
        self.detecciones = None          # lo nuevo desde la vuelta anterior
        self.anterior = None             # hora de la vuelta anterior
        # Si no llega nada de la ESP32, el conductor pausa la maniobra (conexion.py)
        self.tras_reinicio = AnguloTrasReinicio(v['conexion_espera_s'])
        self.vigia = VigiaConexion(v['conexion_espera_s'], v['conexion_hueco_max_s'],
                                   v['conexion_parejo_s'])

        datos = qos_profile_sensor_data
        self.create_subscription(Float32MultiArray, 'distancias', self.al_medir, datos)
        self.create_subscription(Float32, 'imu/angulo', self.al_girar_imu, datos)
        self.create_subscription(String, 'imu/estado', self.al_estado_imu, 10)
        self.create_subscription(Float32MultiArray, 'velocidad_ruedas', self.al_medir_ruedas, datos)
        self.create_subscription(String, 'estado_motores', self.al_estado_motores, 10)
        self.create_subscription(DetectionArray, '/vision/detections', self.al_ver, 10)
        self.create_subscription(Lugar, '/navegacion/lugar', self.al_llegar_a_lugar, 10)
        # 11/12: volviendo, mapeo avisa cuantos cm del tramo puede ir a velocidad_vuelta
        self.create_subscription(Float32, '/navegacion/rapido_cm', self.al_cambiar_rapido, 10)
        guardado = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'modo_actual', self.al_cambiar_modo, guardado)
        self.create_subscription(Odometry, '/navegacion/poner_posicion', self.al_poner, 10)

        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel_auto', 10)
        self.pub_posicion = self.create_publisher(Odometry, 'odom_laberinto', 10)
        self.pub_reiniciar = self.create_publisher(Empty, '/navegacion/reiniciar_detector', 10)
        self.pub_mirar = self.create_publisher(Empty, '/navegacion/mirar_alrededor', 10)
        self.pub_salida = self.create_publisher(String, '/navegacion/salida_tomada', 10)
        self.pub_lugar = self.create_publisher(Lugar, '/navegacion/lugar', 10)
        self.pub_aviso = self.create_publisher(String, 'navegacion/aviso', 10)
        # 11/12: el servo de la camara (lo lee la vision; camara_panel se lo pasa a la ESP32-CAM)
        self.pub_servo = self.create_publisher(Float32, 'camara/cmd', 10)
        self.pub_estado = self.create_publisher(String, 'navegacion/estado_mover', 10)

        grupo = ReentrantCallbackGroup()
        self.create_timer(1.0 / v['frecuencia_hz'], self.vuelta, callback_group=grupo)
        self.create_timer(v['periodo_estado_s'], self.publicar_estado, callback_group=grupo)
        # '/mover' con barra: Decision y Mapeo lo piden asi, y sin ella en el robot (namespace
        # /prometeo) quedaba en /prometeo/mover y nadie lo encontraba
        ActionServer(self, Mover, '/mover', execute_callback=self.atender,
                     goal_callback=lambda _pedido: GoalResponse.ACCEPT,
                     cancel_callback=lambda _pedido: CancelResponse.ACCEPT,
                     callback_group=grupo)
        self.get_logger().info('Mover listo. Espero a que la llave pase a automatico')

    # --- valores ----------------------------------------------------------------

    def leer_valores(self):
        """Lee todos los valores. Si falta alguno, no arranca y dice cuales."""
        valores, faltan = {}, []
        libre = ParameterDescriptor(dynamic_typing=True)
        for nombre in ENTEROS + DECIMALES:
            valor = self.declare_parameter(nombre, descriptor=libre).value
            if valor is None:
                faltan.append(nombre)
            else:
                valores[nombre] = int(valor) if nombre in ENTEROS else float(valor)
        if faltan:
            raise RuntimeError(
                'Faltan valores: %s. Lanzar con autonomia.launch.py, o agregar --ros-args '
                '--params-file con config/partida.yaml y config/robot.yaml' % ', '.join(faltan))
        return valores

    @staticmethod
    def armar_conductor(v):
        r = math.radians
        geo = Geometria(v['sensor_frente_adelante_cm'], v['sensor_costado_al_costado_cm'],
                        v['sensor_costado_adelante_cm'])
        radio_giro = math.hypot(v['robot_largo_cm'] / 2, v['robot_ancho_cm'] / 2)
        giro = ParametrosGiro(
            r(v['tolerancia_giro_grados']), r(v['tolerancia_aceptable_grados']),
            v['espera_quieto_s'], v['max_correcciones'], v['factor_suave'], v['ganancia_giro'],
            v['giro_min'], v['giro_max'], r(v['margen_media_vuelta_grados']),
            r(v['sin_moverse_grados']), v['sin_moverse_s'], v['despegue_cm'],
            v['velocidad_despegue'], v['tiempo_max_despegue_s'], v['max_despegues'],
            r(v['sacudida_grados']), v['max_sacudidas'], v['tiempo_max_giro_s'])
        acomodo = ParametrosAcomodo(
            v['tolerancia_acomodo_cm'], v['velocidad_acomodo'], v['velocidad_acomodo_min'],
            v['paso_velocidad_acomodo'], v['ganancia_acomodo'], v['lecturas_mediana'],
            v['espera_quieto_s'], v['sin_moverse_acomodo_s'], v['tiempo_max_acomodo_s'],
            v['distancia_parar_cm'], v['costado_minimo_cm'], radio_giro, v['margen_giro_cm'],
            r(v['angulo_recentrar_grados']), v['max_recentrados'],
            v['umbral_abierto_sin_ancho_cm'], frenado_cm=v['frenado_acomodo_cm'],
            espera_quieto_max_s=v['espera_quieto_max_acomodo_s'],
            corre_giro_izq_cm=v['corre_giro_izq_cm'], corre_giro_der_cm=v['corre_giro_der_cm'])
        avance = ParametrosAvance(
            v['velocidad_avance'], v['velocidad_avance_min'], v['distancia_parar_cm'],
            v['frenar_sin_ancho_cm'], v['pared_max_firmware_cm'], v['ganancia_seguir'],
            v['ganancia_seguir_d'], v['giro_max_seguir'], v['lecturas_ancho'],
            v['variacion_ancho_cm'], v['frente_testigo_max_cm'], v['tramo_testigo_cm'],
            v['tolerancia_testigo'], v['ventana_atascado_s'], v['movimiento_minimo_cm'],
            v['despegue_avance_cm'], v['max_intentos_atascado'], v['costado_max_pasillo_cm'],
            v['salto_ancho_cm'], v['frente_pegado_cm'], v['segundos_pegado'],
            v['encoders_seguro_cm'], v['max_contradicciones'], rampa_s=v['rampa_avance_s'],
            lecturas_testigo=v['lecturas_mediana'],
            correccion_max_testigo_cm=v['correccion_max_testigo_cm'],
            ganancia_rumbo=v['ganancia_rumbo'], giro_max_rumbo=v['giro_max_rumbo'],
            centrado_grados_por_cm=v['centrado_grados_por_cm'],
            centrado_max_grados=v['centrado_max_grados'],
            centrado_zona_muerta_cm=v['centrado_zona_muerta_cm'],
            parar_avance_cm=v['parar_avance_cm'], lecturas_parar=v['lecturas_parar'],
            parar_venia_cm=v['parar_venia_cm'], parar_venia_s=v['parar_venia_s'])
        acercar = ParametrosAcercar(
            v['velocidad_acercarse'], v['velocidad_acercarse_min'], v['velocidad_a_ciegas'],
            v['ganancia_centrar'], v['giro_max_acercarse'], r(v['angulo_max_avanzando_grados']),
            v['frenar_desde_cm'], v['distancia_para_alinear_cm'], v['confianza_cubo'],
            v['lecturas_cubo'], v['tiempo_sin_ver_s'], v['espera_quieto_s'],
            v['max_alineaciones'], v['max_a_ciegas_cm'], r(v['giro_busqueda_grados']),
            v['retroceso_busqueda_cm'], v['velocidad_retroceso'], v['costado_minimo_cm'],
            v['max_busquedas'], v['radio_cilindro_cm'], v['margen_cilindro_cm'],
            v['tolerancia_testigo_cm'], v['giro_garra_grados'], v['frente_parar_cubo_cm'],
            v['sin_ver_cerca_s'], v['arrimar_cm'], v['frente_medir_cubo_cm'], v['distancia_final_cubo_cm'],
            v['giro_max_cerca_acercarse'], v['hasta_el_frente_max_cm'],
            v['arrimar_final_cm'])
        bandeja = ParametrosBandeja(
            v['bandeja_velocidad'], v['bandeja_velocidad_cerca'], v['bandeja_cerca_cm'],
            v['ganancia_centrar'], v['giro_max_acercarse'], v['bandeja_confianza'],
            v['bandeja_tiempo_sin_ver_s'], v['bandeja_frente_pegado_cm'], v['bandeja_extra_cm'],
            v['bandeja_max_derecho_cm'], v['bandeja_quieto_s'], v['movimiento_minimo_cm'])
        garra = Garra(v['garra_al_costado_cm'], v['garra_adelante_cm'], v['garra_tolerancia_cm'],
                      v['robot_largo_cm'] / 2, v['sensor_frente_adelante_cm'])
        return Conductor(geo, giro, acomodo, avance, acercar, garra,
                         v['separacion_efectiva_cm'], r(v['desvio_max_cardinal_grados']),
                         v['reintentos_giro'], v['espera_imu_calibrando_s'],
                         anticipo_inicial=r(v['anticipo_giro_grados']),
                         imu_congelada_s=v['imu_congelada_s'],
                         imu_congelada_ruedas=v['imu_congelada_ruedas'],
                         espera_mirar_s=v['espera_mirar_s'],
                         bandeja=bandeja, retroceso_bandeja_cm=v['bandeja_retroceso_cm'])

    # --- lo que llega -------------------------------------------------------------

    def ahora(self):
        return self.get_clock().now().nanoseconds / 1e9

    def al_medir(self, mensaje):
        if len(mensaje.data) == 3:
            self.distancias = (tuple(distancia_a_lectura(cm) for cm in mensaje.data), self.ahora())
            self.vigia.llego(self.ahora())

    def al_girar_imu(self, mensaje):
        ahora = self.ahora()
        angulo, reinicio = self.tras_reinicio.llego(mensaje.data, ahora)
        if reinicio:
            self.get_logger().warning(
                'la ESP32 se reinicio (la IMU volvio a 0): sigo con el angulo de antes '
                '(correccion %.1f grados)' % self.tras_reinicio.correccion)
        self.imu = (angulo, ahora)
        self.vigia.llego(ahora)

    def al_estado_imu(self, mensaje):
        try:
            self.imu_lista = json.loads(mensaje.data).get('estado') == IMU_LISTA
        except (ValueError, AttributeError):
            self.imu_lista = False

    def al_medir_ruedas(self, mensaje):
        # La placa manda 4 numeros [izq m/s, der m/s, rpm izq, rpm der]: el mover usa los dos primeros
        if len(mensaje.data) >= 2:
            self.ruedas = (tuple(mensaje.data[:2]), self.ahora())
            self.vigia.llego(self.ahora())

    def al_estado_motores(self, mensaje):
        # La placa frena sola: sin ordenes por la red (FAILSAFE), pared adelante (FRENO
        # EMERGENCIA) o al reconectarse (ESPERANDO ORDENES). Mientras, no avanza y no es
        # que este atascado. Lo dice cada 500 ms: se recuerda segundos_frenado.
        if any(t in mensaje.data for t in FRENOS_DE_LA_PLACA):
            self.frenado_hora = self.ahora()

    def al_ver(self, mensaje):
        self.detecciones = list(mensaje.detections)

    def al_cambiar_rapido(self, mensaje):
        with self.lock:
            if mensaje.data > 0:
                self.get_logger().info('Volviendo: los primeros %.0f cm del tramo a %.2f'
                                       % (mensaje.data, self.conductor.velocidad_vuelta))
            self.conductor.rapido_cm = max(0.0, mensaje.data)

    def al_llegar_a_lugar(self, lugar):
        with self.lock:
            self.conductor.llego_un_lugar(lugar)

    def al_cambiar_modo(self, mensaje):
        with self.lock:
            self.conductor.cambio_de_modo(mensaje.data == AUTO, mensaje.data == TERMINADO)
            self.publicar_salidas()

    def al_poner(self, mensaje):
        pose = mensaje.pose.pose
        with self.lock:
            self.conductor.poner_posicion(pose.position.x, pose.position.y,
                                          orientacion_de(pose.orientation))

    # --- el reloj -------------------------------------------------------------------

    def fresco(self, dato):
        valor, hora = dato
        if valor is None or self.ahora() - hora > self.v['edad_max_sensores_s']:
            return None
        return valor

    def frenado(self, ahora):
        return (self.frenado_hora is not None
                and ahora - self.frenado_hora <= self.v['segundos_frenado'])

    def vuelta(self):
        ahora = self.ahora()
        dt = 0.0 if self.anterior is None else ahora - self.anterior
        self.anterior = ahora
        distancias = self.fresco(self.distancias) or (None, None, None)
        izquierda, derecha, frente = distancias
        detecciones, self.detecciones = self.detecciones, None
        entrada = Entrada(izquierda=izquierda, derecha=derecha, frente=frente,
                          imu_grados=self.fresco(self.imu), imu_lista=self.imu_lista,
                          ruedas=self.fresco(self.ruedas), detecciones=detecciones,
                          ahora=ahora, dt=dt, frenado=self.frenado(ahora),
                          desconectada=self.vigia.mirar(ahora))
        with self.lock:
            avance, giro, error = self.conductor.paso_seguro(entrada)
            if error is not None:
                self.get_logger().error('error en el conductor (no me caigo): %s' % error)
            self.publicar_salidas()
            posicion = self.conductor.posicion
            x, y, orientacion = posicion.x, posicion.y, posicion.orientacion()
        orden = Twist()
        orden.linear.x, orden.angular.z = avance, giro
        self.pub_cmd.publish(orden)
        self.publicar_posicion(x, y, orientacion)

    def publicar_estado(self):
        """Le cuenta al panel en que paso esta (navegacion/estado_mover)."""
        with self.lock:
            estado = self.conductor.estado()
        self.pub_estado.publish(String(data=json.dumps(estado)))

    def publicar_posicion(self, x, y, orientacion):
        mensaje = Odometry()
        mensaje.header.stamp = self.get_clock().now().to_msg()
        mensaje.header.frame_id = 'odom'
        mensaje.pose.pose.position.x = x
        mensaje.pose.pose.position.y = y
        mensaje.pose.pose.orientation.z = math.sin(orientacion / 2)
        mensaje.pose.pose.orientation.w = math.cos(orientacion / 2)
        self.pub_posicion.publish(mensaje)

    def publicar_salidas(self):
        """Publica lo que dejo el conductor (llamar con el lock tomado)."""
        for tipo, dato in self.conductor.salidas:
            if tipo == RESULTADO:
                self.resultados[dato[0]] = dato[1]
            elif tipo == REINICIAR_DETECTOR:
                self.pub_reiniciar.publish(Empty())
            elif tipo == PEDIR_MIRAR:
                self.pub_mirar.publish(Empty())
            elif tipo == SALIDA_TOMADA:
                self.pub_salida.publish(String(data=dato))
            elif tipo == AVISAR_CALLEJON:
                lugar = Lugar()
                lugar.tipo = Lugar.CALLEJON
                lugar.x, lugar.y, lugar.orientacion = dato
                lugar.frente_inicial = lugar.frente_final = -1.0
                self.pub_lugar.publish(lugar)
            elif tipo == SERVO_CAMARA:
                self.pub_servo.publish(Float32(data=float(dato)))
            elif tipo == AVISO:
                self.get_logger().warning(dato)
                self.pub_aviso.publish(String(data=dato))
        self.conductor.salidas.clear()

    # --- la accion --------------------------------------------------------------------

    def atender(self, pedido):
        """Atiende un pedido de /mover hasta que el conductor contesta."""
        id_pedido = bytes(pedido.goal_id.uuid)
        meta = pedido.request
        self.get_logger().info(f'Pedido: {meta.accion} {meta.salida} {meta.color}')
        with self.lock:
            aceptado = self.conductor.nuevo_pedido(id_pedido, meta.accion, meta.salida,
                                                   meta.color)
            self.publicar_salidas()
        if not aceptado:
            self.get_logger().warning('Pedido rechazado: la llave no esta en automatico')
            pedido.abort()
            return Mover.Result(resultado=Mover.Result.BLOQUEADA)
        ultimo_latido = 0.0
        resultado = None
        while rclpy.ok() and resultado is None:
            with self.lock:
                if pedido.is_cancel_requested:
                    self.conductor.cancelar(id_pedido)
                    self.publicar_salidas()
                resultado = self.resultados.pop(id_pedido, None)
            if resultado is None:
                if time.monotonic() - ultimo_latido >= self.v['periodo_latido_s']:
                    pedido.publish_feedback(Mover.Feedback())   # "sigo vivo"
                    ultimo_latido = time.monotonic()
                time.sleep(0.02)
        resultado = resultado or Mover.Result.CANCELADA
        self.get_logger().info(f'Pedido {meta.accion} {meta.salida}: {resultado}')
        if resultado == Mover.Result.TERMINADA:
            pedido.succeed()
        elif resultado == Mover.Result.CANCELADA and pedido.is_cancel_requested:
            pedido.canceled()
        else:
            pedido.abort()
        return Mover.Result(resultado=resultado)


def main():
    rclpy.init()
    nodo = None
    try:
        nodo = NodoMover()
        ejecutor = MultiThreadedExecutor()
        ejecutor.add_node(nodo)
        # Red de seguridad: si un callback tira un error (y no es apagar), se anota y
        # el nodo sigue vivo. En la compe no hay Reiniciar.
        while rclpy.ok():
            try:
                ejecutor.spin()
            except (KeyboardInterrupt, ExternalShutdownException):
                raise
            except Exception:         # noqa: BLE001
                nodo.get_logger().error('error en un callback (no me caigo):\n%s'
                                        % traceback.format_exc())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
