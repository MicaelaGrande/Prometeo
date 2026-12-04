import os
import socket
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def unidad(nombre, **args):
    """Incluye launch/unidades/<nombre>.launch.py."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('my_robot_bringup'), 'launch', 'unidades', f'{nombre}.launch.py'])),
        launch_arguments=args.items())


# Nodo que dice "esta unidad ya esta andando" (aunque la haya abierto otro launch)
CLAVE = {'nav': 'relanzador_autonomia', 'camara': 'camara_panel', 'vision': 'vision_node',
         'joystick': 'joystick_modo', 'monitor': 'monitor_topicos'}
# Nodos de la autonomia: si alguno ya corre (autonomia.launch.py a mano), no abrir otra
AUTONOMIA = {'detector_lugares', 'mover', 'mapeo', 'nodo_decision', 'selector_modo'}


def puerto_ocupado(puerto):
    try:
        with socket.create_connection(('127.0.0.1', int(puerto)), timeout=0.3):
            return True
    except OSError:
        return False


def sondear(espera_s=2.0):
    """Mira que hay ya andando en la red ROS (mismo dominio). Devuelve un set de nombres.

    Nombres de nodos tal cual, mas nombres "falsos" para lo que no se ve como nodo:
    buscar_camara (hay quien publica /camera/image_raw) y relanzador_autonomia (corre
    algun nodo de la autonomia).
    """
    import rclpy
    contexto = rclpy.Context()
    rclpy.init(context=contexto)
    nodo = rclpy.create_node('panel_v2_sondeo', context=contexto, start_parameter_services=False)
    try:
        time.sleep(espera_s)   # el descubrimiento DDS tarda un momento
        nombres = {n for n, _ in nodo.get_node_names_and_namespaces()
                   if n != 'panel_v2_sondeo' and not n.startswith('_ros2cli')}
        if nodo.count_publishers('/camera/image_raw'):
            nombres.add('buscar_camara')
        if nombres & AUTONOMIA:
            nombres.add('relanzador_autonomia')
        return nombres
    finally:
        nodo.destroy_node()
        rclpy.shutdown(context=contexto)


def generate_launch_description():
    """Panel v2: el panel con pestanas y el launch partido en unidades que se prenden y apagan.

        Pestana       Unidad (launch/unidades/)   Que arranca                         Argumento
        ------------  --------------------------  ----------------------------------  ------------
        (siempre)     nucleo                      rosbridge + servidor de la pagina   -
        Manual        joystick                    joy, teleop_twist_joy, joystick_modo joystick
        Navegacion    navegacion                  relanzador -> autonomia.launch.py   navegacion
        Camara        camara                      buscar_camara, camara_panel, estado camara
        Camara        vision                      vision_node, distancias_a_range     vision
        Topics        diagnostico                 monitor_topicos (el mas caro)       monitor
        Salud         (sin nodos propios: lee lo de las demas)

    Robot real (firmware de navegacion_bajo, topics en /prometeo):
        ros2 launch my_robot_bringup panel_v2.launch.py
    Modo liviano (sin camara, vision ni monitor: solo manejar y navegar):
        ros2 launch my_robot_bringup panel_v2.launch.py camara:=false monitor:=false
    Gazebo (topics sin namespace), con gazebo.launch.py ... joystick:=false:
        ros2 launch my_robot_bringup panel_v2.launch.py ns:=/ camara:=false joystick:=false

    http://localhost:8082 (o http://<ip-de-esta-compu>:8082). Puertos: 8082 pagina,
    9092 rosbridge, 8083 camara. No choca con test_motores (8081/9091) ni con el
    dashboard (8080/9090). Es la alternativa a panel.launch.py: no lanzar los dos juntos.

    Solo arranca lo que falta: antes de lanzar mira la red ROS y los puertos, y si un nodo
    (o el servidor web, o el video) ya esta andando -aunque lo haya abierto otro launch u
    otra terminal- no lo repite. Los avisos salen como "Ya corre: ...". Una unidad con sus
    nodos ya andando cuenta como activa y su pestana funciona. reusar:=false lo desactiva
    y lanza todo lo pedido. Hace falta el mismo ROS_DOMAIN_ID que los otros nodos.

    El panel solo se suscribe a los topics de la pestana abierta (y a los pocos de la
    barra de arriba), asi que una pestana cerrada no le cuesta nada a rosbridge.
    """
    arguments = [
        DeclareLaunchArgument('ns', default_value='prometeo',
                              description="namespace del robot: 'prometeo' (real) o '/' (Gazebo)"),
        DeclareLaunchArgument('web_port', default_value='8082', description='puerto de la pagina'),
        DeclareLaunchArgument('ws_port', default_value='9092', description='puerto de rosbridge'),
        DeclareLaunchArgument('cam_port', default_value='8083', description='puerto del video'),
        DeclareLaunchArgument('navegacion', default_value='true',
                              description='la autonomia (detector, mover, mapeo, Decision, llave)'),
        DeclareLaunchArgument('sin_brazo', default_value='false',
                              description='false: garra a mano (botones Listo / No pude). '
                                          'true: Decision hace de cuenta que agarro el cubo'),
        DeclareLaunchArgument('joystick', default_value='true', description='el joystick Xbox'),
        DeclareLaunchArgument('camara', default_value='true', description='la ESP32-CAM'),
        DeclareLaunchArgument('vision', default_value='true',
                              description='deteccion sobre la camara (necesita camara:=true)'),
        DeclareLaunchArgument('monitor', default_value='true',
                              description='monitor de todos los topics (pestana Topics)'),
        DeclareLaunchArgument('reusar', default_value='true',
                              description='true: no lanzar lo que ya esta andando (nodos, puertos)'),
        DeclareLaunchArgument('camara_ip', default_value='192.168.4.1'),
        DeclareLaunchArgument('camara_mac', default_value='d4:e9:f4:8a:b6:69'),
        DeclareLaunchArgument('camara_estado_url', default_value='http://192.168.4.1:81/status'),
        DeclareLaunchArgument(
            'calibracion',
            default_value=PathJoinSubstitution([FindPackageShare('my_robot_bringup'), 'config',
                                                'calibracion_camara_ov3660.npz'])),
    ]

    # El firmware de la ESP32 habla en el dominio ROS 33 (main.c): sin el mismo dominio el
    # panel no ve nada, aunque el agente micro-ROS diga que se conecto. Si ya hay un
    # ROS_DOMAIN_ID en la terminal se respeta ese. Se pone aca (y no con un SetEnvironment-
    # Variable) porque el sondeo de abajo tambien lo necesita.
    dominio_propio = bool(os.environ.get('ROS_DOMAIN_ID'))
    os.environ.setdefault('ROS_DOMAIN_ID', '33')
    aviso_dominio = LogInfo(msg=['ROS_DOMAIN_ID = ', os.environ['ROS_DOMAIN_ID'],
                                 '' if dominio_propio else ' (por defecto: el del firmware)',
                                 '. El agente micro-ROS tiene que usar el mismo.'])
    return LaunchDescription([aviso_dominio] + arguments + [OpaqueFunction(function=lanzar)])


def lanzar(context):
    """Decide que unidades y nodos faltan y arma las inclusiones."""
    v = lambda n: LaunchConfiguration(n).perform(context)
    pedido = {u: v(a) == 'true' for u, a in (('nav', 'navegacion'), ('camara', 'camara'),
                                             ('vision', 'vision'), ('joystick', 'joystick'),
                                             ('monitor', 'monitor'))}
    pedido['vision'] = pedido['vision'] and pedido['camara']

    corriendo = sondear() if v('reusar') == 'true' else set()
    if v('reusar') == 'true':
        if puerto_ocupado(v('web_port')):
            corriendo.add('servidor_web')
        if puerto_ocupado(v('ws_port')):
            corriendo.add('rosbridge_panel')
    # Una unidad cuenta como activa si se pidio o si su nodo clave ya anda: su pestana sirve
    activas = {u for u in pedido if pedido[u] or CLAVE[u] in corriendo}
    # Lo que no se pidio no se lanza; lo pedido se lanza menos lo que ya anda
    omitir = ','.join(sorted(corriendo))
    acciones = []
    if corriendo:
        acciones.append(LogInfo(msg='Ya corre (no se repite): ' + ', '.join(sorted(corriendo))))

    comun = {'omitir': omitir}
    acciones.append(unidad(
        'nucleo', ns=LaunchConfiguration('ns'), web_port=LaunchConfiguration('web_port'),
        ws_port=LaunchConfiguration('ws_port'), cam_port=LaunchConfiguration('cam_port'),
        pagina='panel_v2.html', unidades=','.join(u for u in ('nav', 'camara', 'vision', 'joystick', 'monitor') if u in activas),
        **comun))
    if pedido['nav']:
        acciones.append(unidad('navegacion', ns=LaunchConfiguration('ns'),
                               sin_brazo=LaunchConfiguration('sin_brazo'), **comun))
    if pedido['camara']:
        acciones.append(unidad('camara', camara_ip=LaunchConfiguration('camara_ip'),
                               camara_mac=LaunchConfiguration('camara_mac'),
                               calibracion=LaunchConfiguration('calibracion'),
                               cam_port=LaunchConfiguration('cam_port'),
                               camara_estado_url=LaunchConfiguration('camara_estado_url'), **comun))
    if pedido['vision']:
        acciones.append(unidad('vision', ns=LaunchConfiguration('ns'), **comun))
    if pedido['joystick']:
        acciones.append(unidad('joystick', ns=LaunchConfiguration('ns'), **comun))
    if pedido['monitor']:
        acciones.append(unidad('diagnostico', **comun))
    return acciones
