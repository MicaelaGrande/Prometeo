# Nodo mapeo (T3) y exploracion (T4): llena la libreta del recorrido con los avisos
# del detector, y cuando Decision no sabe por donde ir, elige con la libreta.
# Las cuentas estan en libreta.py (Libreta) y exploracion.py (elegir_salida); este
# nodo solo las conecta con ROS.
#
# Exploracion va en este mismo nodo porque necesita la libreta al dia: si fuera otro
# nodo, podria elegir antes de que se anote el lugar donde esta.
#   /decision/explorar (Empty, de Decision) ──► elegir_salida() ──► /mover
#
# Y la vuelta al inicio (T8): atiende la accion /volver (la pide Decision cuando
# agarro el cubo). Tambien necesita la libreta al dia, por eso va aca.
#   1. Si esta en un tramo (salio de un lugar y todavia no llego al siguiente, por
#      ejemplo despues de agarrar el cubo), da media vuelta y vuelve a ese lugar.
#   2. En cada lugar calcula el camino mas rapido a la largada (vuelta.py, Dijkstra)
#      y le pide a /mover la primera salida. Recalcula en cada lugar.
#   3. En el primer lugar sale hacia la largada y avanza lo que tardo al principio de
#      la ronda. Ahi da media vuelta, sola (PROVISORIO: para probar la navegacion
#      sola. Despues la camara va a reconocer el contenedor y se va a acercar).
#   4. Al llegar le avisa a la libreta (llegar_a_la_largada: la largada es el lugar 0,
#      pero el detector no la reconoce). Despues de la media vuelta queda mirando
#      hacia adentro, como al arrancar: la posicion de laberinto vuelve a (0, 0)
#      mirando al norte. Contesta TERMINADA: Decision pide soltar el cubo y sigue con
#      el proximo color.
# Si no hay camino (la libreta quedo partida), pide AYUDA.
#
# Retomar (/decision/retomar, cuando abandonan el color): no vuelve a la largada. Cancela
# la vuelta si habia, da media vuelta en el pasillo y vuelve al ultimo lugar. Ahi
# Decision decide de nuevo con el proximo color: su flecha, o Exploracion (una salida sin
# probar, o retroceder al lugar con opciones mas cercano).
#
# modo_actual (de la llave, ver prometeo_interfaces/msg/Modo.msg): solo trabaja en AUTO.
# La PRIMERA vez que pasa a AUTO arranca la ronda: la libreta sale de la largada (lugar 0)
# hacia el norte, y se anota la hora para medir el primer tramo. Si despues pasan a MANUAL
# (plan B: acomodarlo un poco) y vuelven a AUTO, sigue con la libreta como estaba.
# En TERMINADO no hace nada mas.
#
#   /navegacion/lugar (detector)        ──► Libreta.anotar()        ──┐
#   /navegacion/salida_tomada (/mover)  ──► Libreta.tomar_salida()  ──┴──► mapeo/libreta (JSON)
#                                                                         (lo dibuja el panel)
#
# mapeo/libreta es un String con JSON, el formato que espera el panel
# (Documentacion/ARQUITECTURA.md, seccion 6): {"lugares": [...], "actual": 1, "camino": []}.
# Se publica guardado (transient_local): quien se conecta tarde recibe la ultima.
# "camino" queda vacio hasta que exista /volver (Dijkstra).
#
# La orientacion para tomar_salida es la del aviso del lugar, no la de ese momento:
# /mover publica la salida antes de girar, pero asi no depende del orden.
#
# Anclar (parametro anclar, prendido): /odom acumula error (en Gazebo ~50 cm en una
# vuelta). Cuando reconoce un lugar ya anotado, sin dudas (un solo parecido), corrige la
# posicion del mover: le suma lo que se corrio el aviso respecto del lugar guardado.
#   corrimiento = lugar guardado - aviso;  posicion nueva = posicion de ahora + corrimiento
# Se suma a la posicion de ahora (odom_laberinto) y no se pone la del lugar, porque el
# robot pudo moverse un poco desde que el detector aviso. La orientacion no se toca.

import json
import math
from collections import deque
from dataclasses import asdict

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import Bool, Empty, Float32, Float32MultiArray, String

from huggin_vision_msgs.msg import DetectionArray

from prometeo_interfaces.action import Mover, Volver
from prometeo_interfaces.msg import Lugar as AvisoLugar
from prometeo_navigation.bandeja import bandeja_entera
from prometeo_navigation.exploracion import elegir_salida
from prometeo_navigation.libreta import LARGADA, Libreta, correccion_de_ancla, salida_hacia
from prometeo_navigation.modos import AUTO
from prometeo_navigation.vuelta import camino_a_la_largada

# Si no se sabe cuanto tardo el primer tramo (la largada), avanza esto antes de frenar
SEGUNDOS_LARGADA_SI_NO_SE_SABE = 3.0

# La bandeja (11/12): al final de la vuelta, si la camara la ve en VISTAS_BANDEJA de las
# ultimas IMAGENES_BANDEJA imagenes, adelante y a menos de DISTANCIA_MAX_BANDEJA_M, el
# robot se acerca y se pega a ella en vez de dar media vuelta.
VISTAS_BANDEJA = 3
IMAGENES_BANDEJA = 5
DISTANCIA_MAX_BANDEJA_M = 1.6
CONFIANZA_BANDEJA = 0.5
# Saludo con la garra al terminar la ronda: [base, hombro, codo, pinza] (grados, como el
# panel). Brazo en reposo; pinza 90 = abierta, 30 = cerrada. Abre y cierra dos veces.
SALUDO = ([100.0, 30.0, 20.0, 90.0], [100.0, 30.0, 20.0, 30.0],
          [100.0, 30.0, 20.0, 90.0], [100.0, 30.0, 20.0, 30.0],
          [100.0, 30.0, 20.0, 90.0])
SALUDO_PASO_S = 0.8


def libreta_a_json(libreta, camino=()):
    """La libreta como texto JSON, en el formato que dibuja el panel.

    camino: los numeros de lugar de la vuelta (el panel la dibuja en verde).
    """
    return json.dumps({
        'lugares': [asdict(hoja) for hoja in libreta.todas_las_hojas()],
        'actual': libreta.actual.numero if libreta.actual is not None else None,
        'camino': list(camino),
    })


# 11/12: volviendo, deja de ir rapido esto antes del final conocido del tramo (m)
MARGEN_RAPIDO_M = 0.7

class NodoMapeo(Node):

    def __init__(self):
        super().__init__('mapeo')
        margen_m = self.declare_parameter('margen_m', 0.30).value
        margen_camino_m = self.declare_parameter('margen_camino_m', 1.0).value
        self.anclar = self.declare_parameter('anclar', True).value
        # Salto maximo al anclar (partida.yaml, anclar_max_cm; 0 = sin limite)
        self.anclar_max_m = self.declare_parameter('anclar_max_cm', 30.0).value / 100
        self.pose_ahora = None    # la ultima de odom_laberinto (para anclar)
        # 08/12: el mismo cruce visto de nuevo al salir "adelante" (ver libreta._el_mismo_cruce)
        margen_cruce_m = self.declare_parameter('margen_cruce_m', 0.6).value
        self.libreta = Libreta(margen_m, margen_camino_m=margen_camino_m,
                               margen_cruce_m=margen_cruce_m)
        self.orientacion = None   # la del ultimo aviso
        self.activo = False       # solo trabaja en automatico (la llave arranca en MANUAL)
        self.hora_inicio = None   # cuando arranco la ronda en automatico (para la largada)
        # La vuelta (/volver)
        self.volviendo = None     # el pedido en curso, o None
        self.fin_volver = None
        self.camino = []          # para el panel
        self.ignorar_salida = False   # la media vuelta en el pasillo no es salir de un lugar
        self.segundos_final = None    # cuanto avanzar desde el primer lugar hasta la largada
        self.temporizador = None
        # Durante la media vuelta en el pasillo del cubo no se anotan lugares: el cilindro
        # esta cerca y el detector podria creer que es un callejon.
        self.ignorar_lugares = False
        # La bandeja (11/12): None = no la busca; si no, las ultimas imagenes (True = la vio)
        self.mirando_bandeja = None
        self.en_la_bandeja = False     # pegado a la bandeja, esperando que suelten el cubo
        # 11/12: mientras se acerca a la bandeja no anota lugares: la bandeja adelante
        # parece un callejon (en la largada, que no lo es). Al cubo si: ahi el callejon
        # suele ser de verdad (Micaela, 11/12)
        self.bandeja_en_curso = False
        self.saludo = None             # los pasos que faltan del saludo de la garra

        guardado = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(AvisoLugar, '/navegacion/lugar', self.al_llegar, 10)
        self.create_subscription(String, '/navegacion/salida_tomada', self.al_salir, 10)
        self.create_subscription(String, 'modo_actual', self.al_cambiar_modo, guardado)
        self.create_subscription(Empty, '/decision/explorar', self.al_pedir_explorar, 10)
        self.create_subscription(Empty, '/decision/retomar', self.al_retomar, 10)
        # PROVISORIO (08/12): boton "Volver (prueba)" del panel. Ver al_probar_volver
        self.create_subscription(Empty, 'navegacion/probar_volver', self.al_probar_volver, 10)
        self.create_subscription(Odometry, 'odom_laberinto', self.al_moverse, 10)
        self.pub_libreta = self.create_publisher(String, 'mapeo/libreta', guardado)
        self.mover = ActionClient(self, Mover, '/mover')
        self.pub_aviso = self.create_publisher(String, 'navegacion/aviso', 10)
        self.pub_posicion = self.create_publisher(Odometry, '/navegacion/poner_posicion', 10)
        # La bandeja (11/12): la ve la camara, se apaga el freno para pegarse, Decision dice
        # si quedan colores despues de soltar, y al terminar la garra saluda.
        self.create_subscription(DetectionArray, '/vision/detections', self.al_ver, 10)
        self.create_subscription(String, '/decision/estado', self.al_estado_decision, 10)
        self.pub_seguridad = self.create_publisher(Bool, '/prometeo/seguridad_habilitada', 10)
        # 11/12: volviendo, cuantos cm del tramo puede ir rapido el mover (velocidad_vuelta)
        self.pub_rapido = self.create_publisher(Float32, '/navegacion/rapido_cm', 10)
        self.pub_brazo = self.create_publisher(Float32MultiArray, '/prometeo/brazo/cmd', 10)
        ActionServer(self, Volver, '/volver', self.ejecutar_volver,
                     cancel_callback=self.al_cancelar_volver)
        self.publicar()
        self.get_logger().info(f'Mapeo listo (margen {margen_m} m)')

    def al_llegar(self, aviso):
        if not self.activo:
            return
        if self.ignorar_lugares:
            self.get_logger().info(f'Ignoro el aviso ({aviso.tipo}): doy media vuelta')
            return
        if self.bandeja_en_curso:
            self.get_logger().info(f'Ignoro el aviso ({aviso.tipo}): me estoy acercando a '
                                   'la bandeja')
            return
        self.orientacion = aviso.orientacion
        hoja, es_nuevo = self.libreta.anotar(
            aviso.tipo, aviso.x, aviso.y, aviso.orientacion, list(aviso.salidas), self.ahora())
        salidas = ', '.join(f'{s.direccion} {s.estado}' for s in hoja.salidas)
        if self.libreta.aviso:
            self.get_logger().warning('Libreta: ' + self.libreta.aviso)
            self.libreta.aviso = ''
        if self.libreta.sigue_en_el_mismo:
            self.get_logger().info(
                f'Sigo en el {hoja.numero}: el detector lo volvio a avisar al salir. '
                f'No lo anoto de nuevo ni anclo [{salidas}]')
            self.publicar()
            if self.volviendo is not None:
                self.dar_paso(hoja, aviso.orientacion)
            return
        self.get_logger().info(
            f'{"Lugar NUEVO" if es_nuevo else "Ya estuve en el"} {hoja.numero}: '
            f'{hoja.tipo} ({hoja.x:.2f}, {hoja.y:.2f}) [{salidas}]')
        if not es_nuevo:
            self.anclar_en(hoja, aviso)
        self.publicar()
        if self.volviendo is not None:
            self.dar_paso(hoja, aviso.orientacion)

    def al_salir(self, mensaje):
        if self.ignorar_salida:
            self.ignorar_salida = False
            return
        if self.orientacion is None:
            return
        camino = self.libreta.tomar_salida(self.orientacion, mensaje.data, self.ahora())
        if camino is None:
            self.get_logger().warning(f'Salida "{mensaje.data}" sin lugar en la libreta')
            return
        self.get_logger().info(
            f'Sale del {self.libreta.actual.numero} hacia el {camino.direccion}')
        self.publicar()

    def al_cambiar_modo(self, mensaje):
        activo = mensaje.data == AUTO
        if activo == self.activo:
            return   # la llave repite el modo una vez por segundo
        self.activo = activo
        if activo and self.hora_inicio is None:
            # Arranca la ronda: sale de la largada (lugar 0) y desde aca se mide el
            # primer tramo, hasta el primer lugar
            self.hora_inicio = self.ahora()
            self.libreta.arrancar(self.hora_inicio)
            self.publicar()
            self.get_logger().info('Automatico: arranca la ronda, anoto lugares')
        elif activo:
            # 10/12, plan B: pasaron a MANUAL para acomodarlo un poco (por ejemplo frente
            # al cubo) y volvieron a AUTO. La ronda sigue con la libreta como estaba: no
            # vuelve a la largada. La posicion la siguen contando las ruedas. Si lo sacaron
            # a otro pasillo, la libreta no lo sabe. Ronda nueva: reiniciar el stack.
            self.get_logger().info('Automatico otra vez: sigo la ronda con la libreta como estaba')
        else:
            # En MANUAL no anota nada: lo que mueva la persona no son lugares de la ronda.
            self.get_logger().info(f'Modo {mensaje.data}: no anoto mas')

    def al_pedir_explorar(self, _mensaje):
        if not self.activo or self.orientacion is None:
            return
        if self.volviendo is not None:
            # Volviendo manda el camino de vuelta, no Exploracion. Con Decision volviendo
            # no pasa; con el boton de prueba si (Decision sigue explorando)
            self.get_logger().info('Explorar: estoy volviendo, no exploro')
            return
        salida = elegir_salida(self.libreta, self.orientacion)
        if salida is None:
            self.get_logger().warning('Explorar: no hay lugar actual en la libreta')
            return
        self.get_logger().info(f'Explorar: elijo {salida}')
        if not self.mover.server_is_ready():
            self.get_logger().warning('/mover todavia no responde, mando igual')
        self.mover.send_goal_async(Mover.Goal(accion=Mover.Goal.IR_A_SALIDA, salida=salida))

    # ------------------------------ /volver ------------------------------

    async def ejecutar_volver(self, pedido):
        self.volviendo = pedido
        self.publicar()
        self.fin_volver = Future()
        self.get_logger().info(f'Volver a la largada (cubo: "{pedido.request.color}")')
        self.arrancar_volver()
        resultado = await self.fin_volver
        self.volviendo = None
        self.camino = []
        self.publicar()
        if resultado == Volver.Result.TERMINADA:
            pedido.succeed()
        elif resultado == Volver.Result.CANCELADA and pedido.is_cancel_requested:
            pedido.canceled()     # la cancelo Decision
        else:
            # Bloqueada, o cortada desde adentro (retomar): abortada. El resultado
            # igual dice cual fue (CANCELADA en el caso de retomar).
            pedido.abort()
        return Volver.Result(resultado=resultado)

    def arrancar_volver(self):
        if self.libreta.saliendo_por is not None or not self.libreta.lugares:
            # 1. Esta en un tramo (por ejemplo, el del cubo): media vuelta y vuelve al
            #    lugar de donde salio. No se une nada: va a llegar otra vez al mismo
            #    lugar, y esa salida sigue PENDIENTE (ver PENDIENTE en libreta.py).
            self.libreta.saliendo_por = None
            self.ignorar_salida = True
            self.ignorar_lugares = True
            if not self.libreta.lugares:
                # Todavia no paso por ningun lugar: vuelve lo que avanzo desde el inicio
                self.segundos_final = self.ahora() - (self.hora_inicio or self.ahora())
            self.pedir_mover(Mover.Goal.VUELTA, ultimo=not self.libreta.lugares,
                             al_final=lambda _resultado: setattr(self, 'ignorar_lugares', False))
        elif self.libreta.actual is not None and self.orientacion is not None:
            self.dar_paso(self.libreta.actual, self.orientacion)
        # Si no: espera a que el detector avise un lugar

    def al_retomar(self, _mensaje):
        """Abandonaron el color: deja de volver y regresa al ultimo lugar."""
        self.get_logger().info('Retomar: abandonaron el color, vuelvo al ultimo lugar')
        if self.fin_volver is not None and not self.fin_volver.done():
            self.fin_volver.set_result(Volver.Result.CANCELADA)
        if self.activo:
            self.retomar()

    def retomar(self):
        if self.libreta.saliendo_por is not None:
            # En el tramo del cubo: media vuelta hasta el lugar de donde salio.
            # Esa salida sigue PENDIENTE: no se sabe que hay mas alla del cubo (puede
            # ser un callejon o una zona abierta). Ver PENDIENTE en libreta.py.
            self.libreta.saliendo_por = None
            self.ignorar_salida = True
            self.ignorar_lugares = True
            self.pedir_mover(Mover.Goal.VUELTA, ultimo=False, siempre=True,
                             al_final=lambda _resultado: setattr(self, 'ignorar_lugares', False))
        elif self.libreta.actual is not None:
            # Ya esta en un lugar: que Exploracion elija otro camino
            self.al_pedir_explorar(None)

    # ---------- PROVISORIO (08/12): probar la vuelta desde el panel ----------
    # Para probar volver sin camara (sin cubo, Decision nunca pide /volver). Hace lo mismo
    # que /volver pero sin la accion. BORRAR cuando Decision pida la vuelta en las pruebas
    # (y el boton "Volver (prueba)" de panel.html / panel_v2.html y el topic del puente).
    def al_probar_volver(self, _mensaje):
        if not self.activo:
            self.avisar('Volver (prueba): primero pasa a automatico y mapea unos lugares')
            return
        if self.volviendo is not None:
            self.avisar('Volver (prueba): ya estoy volviendo')
            return
        if self.libreta.actual is self.libreta.largada and self.libreta.saliendo_por is None:
            self.avisar('Volver (prueba): ya estoy en la largada')
            return
        self.avisar('Volver (prueba): vuelvo a la largada por el camino de la libreta')
        self.volviendo = 'prueba'
        self.publicar()
        self.fin_volver = Future()
        self.fin_volver.add_done_callback(self.al_terminar_prueba_volver)
        self.arrancar_volver()

    def al_terminar_prueba_volver(self, futuro):
        self.volviendo = None
        self.camino = []
        self.publicar()
        self.avisar(f'Volver (prueba): termino ({futuro.result()})')
    # ---------- fin PROVISORIO ----------

    def al_cancelar_volver(self, _pedido):
        if self.fin_volver is not None and not self.fin_volver.done():
            self.fin_volver.set_result(Volver.Result.CANCELADA)
        return CancelResponse.ACCEPT

    def dar_paso(self, hoja, orientacion):
        """2. En un lugar: pide la primera salida del camino mas rapido a la largada."""
        if not self.activo:
            return
        pasos = camino_a_la_largada(self.libreta, hoja)
        if pasos is None:
            self.avisar(f'AYUDA: no se volver desde el lugar {hoja.numero} (la libreta quedo '
                        f'partida). Llevalo a mano hasta un lugar conocido')
            return
        self.camino = [numero for numero, _ in pasos]
        self.publicar()
        _, direccion = pasos[0]
        ultimo = len(pasos) == 1
        if ultimo:
            largada = [s for s in hoja.salidas if s.lleva_a == LARGADA]
            self.segundos_final = largada[0].segundos if largada else None
        self.get_logger().info(
            f'Vuelta: {" -> ".join(map(str, self.camino))} -> largada. Salgo al {direccion}')
        # Rapido solo lo que sabe que mide el tramo, menos un margen para frenar antes del
        # lugar siguiente. Sin metros conocidos (o tramo corto): velocidad normal
        tramo = [s for s in hoja.salidas if s.direccion == direccion]
        metros = tramo[0].metros if tramo else None
        rapido_cm = max(0.0, (metros - MARGEN_RAPIDO_M) * 100) if metros else 0.0
        self.pub_rapido.publish(Float32(data=rapido_cm))
        self.pedir_mover(salida_hacia(orientacion, direccion), ultimo)

    def pedir_mover(self, salida, ultimo, al_final=None, intentos=6, siempre=False,
                    accion=Mover.Goal.IR_A_SALIDA):
        """Le pide una salida a /mover. Reintenta si la rechaza (siempre=True: aunque no
        se este volviendo, por ejemplo al retomar).

        al_final: funcion que se llama con el resultado de /mover cuando termina.
        """
        def al_terminar(futuro):
            resultado = futuro.result().result.resultado
            if al_final is not None:
                al_final(resultado)
            if resultado == Mover.Result.TERMINADA and ultimo:
                self.esperar_la_largada()
            # BLOQUEADA: /mover ya pidio AYUDA; sigue cuando el operador lo destrabe

        def reintentar():
            temporizador.cancel()
            if (siempre or self.volviendo is not None) and self.activo:
                self.pedir_mover(salida, ultimo, al_final, intentos - 1, siempre, accion)

        def al_aceptar(futuro):
            nonlocal temporizador
            if futuro.result().accepted:
                futuro.result().get_result_async().add_done_callback(al_terminar)
            elif intentos > 0:
                # Puede ser que /mover todavia este terminando la orden anterior
                temporizador = self.create_timer(0.5, reintentar)
            else:
                self.avisar('AYUDA: /mover no acepta la vuelta')

        temporizador = None

        self.mover.send_goal_async(
            Mover.Goal(accion=accion, salida=salida)
        ).add_done_callback(al_aceptar)

    def esperar_la_largada(self):
        """3. Ya salio hacia la largada: avanza lo que tardo al principio y da media vuelta.

        PROVISORIO, para probar la navegacion sola: no busca el contenedor. Despues la
        camara lo va a reconocer y el robot se va a acercar (eso toca Decision).
        """
        segundos = self.segundos_final or SEGUNDOS_LARGADA_SI_NO_SE_SABE
        self.get_logger().info(f'Hacia la largada: media vuelta en {segundos:.1f} s '
                               '(si veo la bandeja antes, me acerco)')
        self.mirando_bandeja = deque(maxlen=IMAGENES_BANDEJA)

        def llegar():
            self.temporizador.cancel()
            self.mirando_bandeja = None
            self.get_logger().info('Llegue a la largada: doy media vuelta')
            # Llego mirando hacia afuera, al sur: del arranque al primer lugar no hay
            # giros (el primer giro ES el primer lugar), asi que se entra mirando al norte
            # y se sale mirando al sur. Con esto, la media vuelta se anota como salir de
            # la largada hacia el norte, igual que al arrancar.
            self.orientacion = math.pi
            # El detector no reconoce la largada: el aviso lo da Mapeo
            self.libreta.llegar_a_la_largada(self.ahora())
            self.publicar()
            self.pedir_mover(Mover.Goal.VUELTA, ultimo=False, siempre=True,
                             al_final=self.al_terminar_media_vuelta_en_la_largada)

        self.temporizador = self.create_timer(segundos, llegar)

    def al_terminar_media_vuelta_en_la_largada(self, resultado):
        """4. Ya dio media vuelta en la largada: contesta /volver."""
        if resultado == Mover.Result.TERMINADA:
            self.poner_posicion_en_la_largada()
            fin = Volver.Result.TERMINADA
        else:
            self.avisar(f'AYUDA: no pude dar media vuelta en la largada ({resultado})')
            fin = Volver.Result.BLOQUEADA
        if self.fin_volver is not None and not self.fin_volver.done():
            self.fin_volver.set_result(fin)

    # ------------------------------ La bandeja (11/12) ------------------------------
    # Solo en el ultimo tramo de la vuelta (la de Decision o el boton Volver): explorando
    # nunca se busca la bandeja. Si la ve, en vez de dar media vuelta en la largada:
    #   apaga el freno -> ACERCARSE_BANDEJA (se pega al centro) -> contesta /volver
    #   (Decision pide Soltar; la garra va al color del cubo) -> si Decision sigue
    #   buscando colores: prende el freno, retrocede 5 cm y da media vuelta (como al
    #   arrancar); si termino: se queda y la garra saluda.

    def al_ver(self, mensaje):
        if self.mirando_bandeja is None:
            return
        bandeja = bandeja_entera(mensaje.detections, CONFIANZA_BANDEJA)
        cerca = (bandeja is not None and math.hypot(bandeja.pose.position.x,
                                                    bandeja.pose.position.y)
                 <= DISTANCIA_MAX_BANDEJA_M)
        self.mirando_bandeja.append(cerca)
        if cerca and sum(self.mirando_bandeja) >= VISTAS_BANDEJA:
            self.acercarse_a_la_bandeja(bandeja)

    def acercarse_a_la_bandeja(self, bandeja):
        self.mirando_bandeja = None
        if self.temporizador is not None:
            self.temporizador.cancel()
        self.get_logger().info(
            f'Veo la bandeja a {bandeja.pose.position.x * 100:.0f} cm: apago el freno y me '
            'acerco (no doy media vuelta)')
        # Llega a la largada mirando al sur (hacia la bandeja), como en llegar(): la media
        # vuelta de despues se anota como salir de la largada hacia el norte.
        self.orientacion = math.pi
        self.libreta.llegar_a_la_largada(self.ahora())
        self.publicar()
        self.pub_seguridad.publish(Bool(data=False))
        self.bandeja_en_curso = True
        self.pedir_mover('', ultimo=False, siempre=True, accion=Mover.Goal.ACERCARSE_BANDEJA,
                         al_final=self.al_llegar_a_la_bandeja)

    def al_llegar_a_la_bandeja(self, resultado):
        self.bandeja_en_curso = False
        if resultado == Mover.Result.CANCELADA:
            return
        self.en_la_bandeja = True
        if resultado != Mover.Result.TERMINADA:
            self.avisar(f'No me pude pegar a la bandeja ({resultado}): suelten desde aca')
        else:
            self.get_logger().info('Pegado a la bandeja: termino la vuelta (ahora a soltar)')
        if self.fin_volver is not None and not self.fin_volver.done():
            self.fin_volver.set_result(Volver.Result.TERMINADA)

    def al_estado_decision(self, mensaje):
        texto = mensaje.data
        if 'estado=terminado' in texto:
            if self.saludo is None:
                self.saludar()
        elif self.en_la_bandeja and 'estado=buscando_color' in texto:
            self.salir_de_la_bandeja()

    def salir_de_la_bandeja(self):
        # Soltaron el cubo y quedan colores: retrocede, media vuelta y entra otra vez
        self.en_la_bandeja = False
        self.get_logger().info('Soltaron el cubo y quedan colores: prendo el freno, '
                               'retrocedo y doy media vuelta')
        self.pub_seguridad.publish(Bool(data=True))
        self.pedir_mover(Mover.Goal.VUELTA, ultimo=False, siempre=True,
                         al_final=self.al_terminar_media_vuelta_en_la_largada)

    def saludar(self):
        # Termino la ronda: la garra abre y cierra dos veces (asi se ve que termino)
        self.get_logger().info('Termino la ronda: saludo con la garra')
        self.saludo = list(SALUDO)

        def paso():
            if not self.saludo:
                reloj.cancel()
                return
            self.pub_brazo.publish(Float32MultiArray(data=self.saludo.pop(0)))

        reloj = self.create_timer(SALUDO_PASO_S, paso)

    def al_moverse(self, odom):
        self.pose_ahora = odom.pose.pose

    def anclar_en(self, hoja, aviso):
        """Corrige la posicion del mover con la del lugar reconocido (ver arriba)."""
        if not self.anclar or self.pose_ahora is None:
            return
        if not self.libreta.reconocido_sin_dudas:
            self.get_logger().info(f'No anclo en el {hoja.numero}: no es seguro '
                                   '(lo vi con otra forma, o hay mas de un parecido)')
            return
        correccion = correccion_de_ancla(hoja, aviso.x, aviso.y, self.anclar_max_m)
        if correccion is None:
            salto = math.hypot(hoja.x - aviso.x, hoja.y - aviso.y) * 100
            self.avisar(f'No anclo en el {hoja.numero}: la correccion seria de {salto:.0f} cm '
                        f'(mas de {self.anclar_max_m * 100:.0f}): lo reconozco pero no muevo la posicion')
            return
        dx, dy = correccion
        mensaje = Odometry()
        mensaje.pose.pose.position.x = self.pose_ahora.position.x + dx
        mensaje.pose.pose.position.y = self.pose_ahora.position.y + dy
        mensaje.pose.pose.orientation = self.pose_ahora.orientation
        self.pub_posicion.publish(mensaje)
        self.libreta.corregir_llegada(dx, dy)
        self.get_logger().info(
            f'Anclo en el {hoja.numero}: corrijo la posicion {dx * 100:+.0f}, {dy * 100:+.0f} cm')

    def poner_posicion_en_la_largada(self):
        """La posicion de laberinto vuelve a (0, 0) mirando al norte, como al arrancar.

        Despues de la media vuelta el robot esta en la largada mirando hacia adentro,
        igual que al arrancar la ronda: corregir la posicion borra el error acumulado.
        """
        mensaje = Odometry()
        mensaje.pose.pose.orientation = Quaternion(w=1.0)
        self.pub_posicion.publish(mensaje)
        self.get_logger().info('En la largada: posicion (0, 0) mirando al norte')

    # ------------------------------ Ayudas ------------------------------

    def avisar(self, texto):
        self.get_logger().warning(texto)
        self.pub_aviso.publish(String(data=texto))

    def ahora(self):
        return self.get_clock().now().nanoseconds / 1e9

    def publicar(self):
        self.pub_libreta.publish(String(data=libreta_a_json(self.libreta, self.camino)))
        if self.volviendo is None:
            self.pub_rapido.publish(Float32(data=0.0))


def main():
    rclpy.init()
    nodo = NodoMapeo()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
