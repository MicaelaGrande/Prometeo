import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import (EnvironmentVariable, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Panel de navegacion (T11) + la autonomia. Funciona SIN INTERNET.

    Con este solo comando alcanza: el nodo relanzador_autonomia abre autonomia.launch.py
    (detector, mover, mapeo, Decision y la llave) y la vuelve a abrir con el boton
    Reiniciar, asi cada recorrido arranca de cero. No lanzar autonomia.launch.py aparte:
    quedarian todos los nodos repetidos.

    Robot real (firmware de navegacion_bajo, topics en /prometeo):
        ros2 launch my_robot_bringup panel.launch.py   (garra a mano: botones Listo / No pude)
        ros2 launch my_robot_bringup panel.launch.py sin_brazo:=true    (sin operadores: hace de cuenta)
    Gazebo (topics sin namespace), con gazebo.launch.py ... joystick:=false:
        ros2 launch my_robot_bringup panel.launch.py ns:=/

    Grabacion: cada recorrido autonomo (modo "auto" hasta "terminado") se guarda en
    ~/prometeo_runs/<fecha_hora>/ (solo con grabar:=true; dir_grabaciones:=... para otra
    carpeta, grabar_video:=true para sumar la imagen). Ver correr_autonomo.sh.

    Abrir http://localhost:8082 (o http://<ip-de-esta-compu>:8082 desde otra compu).
    Hay dos paneles con los mismos nodos: /v1 (panel.html, una pantalla) y /v2 (panel_v2.html,
    con pestanas). "/" abre el v1. Cada uno tiene un link al otro arriba a la derecha.
    Puertos: 8082 pagina, 9092 rosbridge, 8083 camara. No choca con test_motores
    (8081/9091) ni con el dashboard (8080/9090).

    El selector de modo (la llave) esta en autonomia.launch.py, no aca, porque tiene que
    volver a MANUAL cada vez que se relanza el recorrido. El freno por obstaculo y
    el centrado los hace la ESP32 (firmware/micro_ros/main/seguridad.c y centrado.c).

    Arranca tambien el joystick Xbox (joystick:=false para no) y la camara (camara:=false
    para no). La camara se busca sola en la red (buscar_camara.py: prueba camara_ip, por
    defecto 192.168.4.1, la del hotspot de la camara, y si no recorre todas las redes de
    esta compu buscando la que tiene la MAC camara_mac) y arranca
    camera_bridge. Botones del joystick en config/joystick_xbox.yaml.

    Vision: vision_mode:=opencv (por defecto, solo colores) o vision_mode:=yolo (YOLO detecta
    y OpenCV mide; el modelo en modelo_yolo, por defecto ~/prometeo_modelos/best.pt).

    Este rosbridge no tiene permiso sobre cmd_vel: el panel maneja por cmd_vel_manual,
    asi todo pasa por el selector. Lo que sale a la ESP32 lo ve en orden_enviada.
    """
    web_dir = PathJoinSubstitution([FindPackageShare('my_robot_bringup'), 'web'])
    ns = LaunchConfiguration('ns')
    # "/prometeo" o "" segun el namespace, para armar los nombres de los topics
    # ns:=/ (o '' desde otro launch) = sin namespace, como en Gazebo
    prefijo = PythonExpression(["('/' + '", ns, "'.strip('/')) if '", ns, "'.strip('/') else ''"])

    arguments = [
        DeclareLaunchArgument('grabar', default_value='false',
                              description='true: graba cada recorrido autonomo (rosbag2)'),
        DeclareLaunchArgument('dir_grabaciones', default_value='~/prometeo_runs',
                              description='carpeta donde se guardan los recorridos grabados'),
        DeclareLaunchArgument('grabar_video', default_value='false',
                              description='true: graba tambien la imagen anotada (pesa mucho)'),
        DeclareLaunchArgument('ns', default_value='prometeo',
                              description="namespace del robot: 'prometeo' (real) o '/' (Gazebo, sin namespace)"),
        DeclareLaunchArgument('web_port', default_value='8082', description='puerto de la pagina'),
        DeclareLaunchArgument('ws_port', default_value='9092', description='puerto de rosbridge'),
        DeclareLaunchArgument('sin_brazo', default_value='false',
                              description='false: garra a mano, Decision espera los botones '
                                          'Listo / No pude (garra_manual). true: hace de cuenta '
                                          'que agarra y suelta (se lo pasa a autonomia.launch.py)'),
        DeclareLaunchArgument('joystick', default_value='true',
                              description='arrancar el joystick Xbox'),
        DeclareLaunchArgument('camara', default_value='true',
                              description='buscar la ESP32-CAM y mostrarla en el panel'),
        DeclareLaunchArgument('camara_ip', default_value='192.168.4.1',
                              description='IP de la ESP32-CAM: la fija de su hotspot. Se prueba primero; '
                                          'si no responde, se busca en todas las redes de esta compu'),
        DeclareLaunchArgument('camara_mac', default_value='d4:e9:f4:8a:b6:69',
                              description="MAC de nuestra ESP32-CAM ('' = cualquier camara)"),
        DeclareLaunchArgument('vision', default_value='true',
                              description='arrancar el nodo de vision (dibuja lo que detecta)'),
        DeclareLaunchArgument('vision_mode', default_value='opencv',
                              description="'opencv' (solo colores) o 'yolo' (YOLO detecta, "
                                          "OpenCV mide)"),
        DeclareLaunchArgument('modelo_yolo', default_value='~/prometeo_modelos/best.pt',
                              description='modelo YOLO (.pt, .onnx o carpeta OpenVINO), '
                                          'solo con vision_mode:=yolo'),
        DeclareLaunchArgument('servidor_yolo', default_value='',
                              description='URL de huggin_vision/yolo_server.py (YOLO en otra '
                                          'compu o en la GPU de la Jetson), p. ej. '
                                          'http://127.0.0.1:8765. Vacio: YOLO corre en el nodo. '
                                          'Con servidor usar python_yolo:=python3'),
        DeclareLaunchArgument('python_yolo',
                              default_value=[EnvironmentVariable('HOME'),
                                             '/prometeo_venv_yolo/bin/python3'],
                              description='Python con YOLO instalado (lo crea '
                                          'huggin_vision/install_yolo.sh)'),
        DeclareLaunchArgument(
            'calibracion',
            default_value=PathJoinSubstitution([FindPackageShare('my_robot_bringup'), 'config',
                                                'calibracion_camara_ov3660.npz']),
            description='calibracion de la ESP32-CAM (copia de firmware/esp32_cam/calibracion)'),
        DeclareLaunchArgument('cam_port', default_value='8083',
                              description='puerto del video para el panel'),
        DeclareLaunchArgument('camara_estado_url', default_value='http://192.168.4.1:81/status',
                              description='pagina de estado de la ESP32-CAM (hotspot)'),
    ]

    topics = PythonExpression([
        "'[' + ','.join(['", prefijo, "' + t for t in ['/modo', '/modo_actual', '/cmd_vel_manual',"
        " '/orden_enviada', '/estado_selector', '/seguridad_habilitada', '/reiniciar',"
        " '/distancias', '/odom', '/odom_laberinto', '/navegacion/aviso', '/navegacion/estado_mover', '/mapeo/libreta',"
        " '/estado_motores', '/velocidad', '/velocidad_ruedas', '/freno_emergencia',"
        " '/brazo/cmd', '/joy', '/motores/liberar',"
        " '/camara/cmd', '/imu/angulo', '/imu/estado', '/imu/calibrar', '/imu/poner_cero',"
        " '/navegacion/probar_volver',"   # PROVISORIO (08/12): boton Volver (prueba)
        " '/relanzador/estado']]"
        " + ['/vision/detections', '/navegacion/lugar', '/navegacion/salida_tomada',"
        " '/decision/estado', '/decision/bandeja',"
        " '/garra/pedido', '/garra/respuesta', '/camara/estado', '/camara/ip', '/camara/ip_actual',"
        " '/monitor/topicos', '/rosout']) + ']'",
    ])

    rosbridge = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_panel',
        parameters=[{
            'port': ParameterValue(LaunchConfiguration('ws_port'), value_type=int),
            'topics_glob': ParameterValue(topics, value_type=str),
            'services_glob': '[/__ninguno__]',
            'params_glob': '[/__ninguno__]',
        }],
        output='screen',
    )

    # /prometeo/distancias -> /ultrasonido/izq, /der, /frente (Range, en metros).
    # Vision usa /ultrasonido/frente para medir la distancia a la pared (config/vision.yaml).
    distancias = Node(package='prometeo_sensores', executable='distancias_a_range',
                      remappings=[('/distancias', [prefijo, '/distancias'])])

    # Joystick: game_controller_node lee el control (numeracion estandar), teleop_twist_joy
    # lo convierte en movimiento por cmd_vel_joy (pasa por el selector) y joystick_modo
    # mira los botones de modo y freno.
    config_joy = PathJoinSubstitution([FindPackageShare('my_robot_bringup'), 'config',
                                       'joystick_xbox.yaml'])
    con_joystick = IfCondition(LaunchConfiguration('joystick'))
    joystick = [
        Node(package='joy', executable='game_controller_node', namespace=ns,
             parameters=[config_joy], condition=con_joystick),
        Node(package='teleop_twist_joy', executable='teleop_node', namespace=ns,
             name='teleop_twist_joy_node', parameters=[config_joy],
             remappings=[('cmd_vel', 'cmd_vel_joy')], condition=con_joystick),
        Node(package='prometeo_navigation', executable='joystick_modo', namespace=ns,
             parameters=[config_joy], condition=con_joystick),
    ]

    con_camara = IfCondition(LaunchConfiguration('camara'))
    vision_yaml = PathJoinSubstitution([FindPackageShare('my_robot_bringup'), 'config',
                                        'vision.yaml'])

    def con_vision(modo):
        """Arranca si hay camara, vision:=true y vision_mode es modo."""
        return IfCondition(PythonExpression([
            "'", LaunchConfiguration('camara'), "' == 'true' and '",
            LaunchConfiguration('vision'), "' == 'true' and '",
            LaunchConfiguration('vision_mode'), "' == '", modo, "'"]))
    camara = [
        # Busca la ESP32-CAM en la red y arranca camera_bridge (-> /camera/image_raw)
        ExecuteProcess(
            cmd=['ros2', 'run', 'my_robot_bringup', 'buscar_camara.py',
                 ['camara_ip:=', LaunchConfiguration('camara_ip')],
                 ['camara_mac:=', LaunchConfiguration('camara_mac')],
                 ['calibracion:=', LaunchConfiguration('calibracion')]],
            output='screen', condition=con_camara,
        ),
        # Vision: detecta flechas, cubos y zonas y publica /vision/annotated con los recuadros
        # (igual que vision_real.launch.py). vision_mode elige cual de los dos nodos arranca;
        # los dos publican los mismos topics /vision/*
        Node(
            package='huggin_vision', executable='object_recognition', name='vision_node',
            namespace=ns,   # pan_topic (camara/cmd) queda en /prometeo/camara/cmd, como la ESP32
            parameters=[vision_yaml],
            output='screen', condition=con_vision('opencv'),
        ),
        Node(
            package='huggin_vision', executable='yolo_recognition', name='vision_node',
            namespace=ns,
            # Corre con el Python del entorno de YOLO; el nodo OpenCV sigue con el del sistema
            prefix=LaunchConfiguration('python_yolo'),
            parameters=[vision_yaml, {'yolo.model_path': LaunchConfiguration('modelo_yolo'),
                                      'yolo.server_url': LaunchConfiguration('servidor_yolo')}],
            output='screen', condition=con_vision('yolo'),
        ),
        # Le pasa la imagen al panel (prefiere la de vision, con los recuadros)
        Node(
            package='my_robot_bringup', executable='camara_panel.py', name='camara_panel',
            parameters=[{'puerto': ParameterValue(LaunchConfiguration('cam_port'), value_type=int)}],
            output='screen', condition=con_camara,
        ),
    ]

    # Monitor: mira todos los topics y le manda un resumen al panel (/monitor/topicos)
    monitor = Node(package='my_robot_bringup', executable='monitor_topicos.py',
                   name='monitor_topicos', output='screen',
                   prefix='nice -n 15')   # es lo menos importante: que no le saque CPU a la camara y la vision
    # Estado del hotspot de la ESP32-CAM: si responde y cuantos estan conectados (/camara/estado)
    estado_camara = Node(
        package='my_robot_bringup', executable='estado_camara.py', name='estado_camara',
        parameters=[{'url': LaunchConfiguration('camara_estado_url')}],
        output='screen', condition=con_camara)

    # Abre autonomia.launch.py (detector, mover, mapeo, Decision y la llave) y la vuelve
    # a abrir con el boton Reiniciar (/reiniciar): asi cada recorrido arranca de cero.
    relanzador = Node(
        package='my_robot_bringup', executable='relanzador_autonomia.py',
        name='relanzador_autonomia', namespace=ns,
        parameters=[{'ns': ns,
                     'sin_brazo': ParameterValue(LaunchConfiguration('sin_brazo'), value_type=bool)}],
        output='screen')

    # PROVISORIO (11/12/2026): el boton Grabar del panel (texto, como grabar.sh). Graba en
    # ~/Prometeo/ros/log/grabaciones; empieza solo la primera vez que pasa a AUTO.
    grabador_panel = Node(package='my_robot_bringup', executable='grabador_panel.py',
                          name='grabador_panel', output='screen', prefix='nice -n 10')

    # Graba cada recorrido autonomo (rosbag2) en dir_grabaciones. Vive aca y no en
    # autonomia.launch.py para sobrevivir al Reiniciar y cerrar bien la grabacion en curso.
    grabador = Node(
        package='prometeo_navigation', executable='grabador_recorrido', name='grabador_recorrido',
        namespace=ns,
        parameters=[os.path.join(get_package_share_directory('my_robot_bringup'), 'config', 'grabacion.yaml'),
                    {'ns': ns,
                     'dir_grabaciones': LaunchConfiguration('dir_grabaciones'),
                     'grabar_video': ParameterValue(LaunchConfiguration('grabar_video'), value_type=bool)}],
        output='screen', condition=IfCondition(LaunchConfiguration('grabar')))

    # Servidor de la pagina (el mismo de panel_v2.launch.py). La raiz abre panel.html;
    # /v1 y /v2 abren cada panel. Escucha en todas las interfaces: se entra por IP.
    unidades = PythonExpression([
        "'nav,monitor' + (',joystick' if '", LaunchConfiguration('joystick'), "' == 'true' else '')"
        " + (',camara' + (',vision' if '", LaunchConfiguration('vision'), "' == 'true' else '')"
        " if '", LaunchConfiguration('camara'), "' == 'true' else '')"])
    web = Node(
        package='my_robot_bringup', executable='servidor_web.py', name='servidor_web',
        arguments=[LaunchConfiguration('web_port'), web_dir, LaunchConfiguration('ws_port'), ns,
                   LaunchConfiguration('cam_port'), 'panel.html', unidades],
        output='screen',
    )

    aviso = LogInfo(msg=['Panel: http://localhost:', LaunchConfiguration('web_port'),
                         '/  (namespace "', ns, '")'])

    # El firmware de la ESP32 habla en el dominio ROS 33 (main.c): sin el mismo dominio el
    # panel no ve nada de lo que publica, aunque el agente micro-ROS diga que se conecto.
    # Si ya hay un ROS_DOMAIN_ID en la terminal se respeta ese.
    dominio = [] if os.environ.get('ROS_DOMAIN_ID') else [SetEnvironmentVariable('ROS_DOMAIN_ID', '33')]
    aviso_dominio = LogInfo(msg=['ROS_DOMAIN_ID = ', os.environ.get('ROS_DOMAIN_ID', '33 (por defecto: el del firmware)'),
                                 '. El agente micro-ROS tiene que usar el mismo.'])

    return LaunchDescription(dominio + [aviso_dominio] + arguments + [rosbridge, web, aviso, monitor, relanzador, grabador, grabador_panel,
                                          estado_camara, distancias] + camara + joystick)
