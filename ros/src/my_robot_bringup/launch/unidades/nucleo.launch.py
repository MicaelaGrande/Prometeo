from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from launch.conditions import IfCondition

def falta(nombre):
    """Solo se lanza si `nombre` no esta en omitir (lo que panel_v2.launch.py vio ya corriendo)."""
    return IfCondition(PythonExpression(
        ["'", nombre, "' not in '", LaunchConfiguration('omitir'), "'.split(',')"]))


def generate_launch_description():
    """Unidad NUCLEO: lo minimo para que el panel exista (siempre se lanza).

    - rosbridge_websocket: el panel habla con ROS por aca. Solo deja pasar los topics de
      la lista (y ningun servicio ni parametro). No suscribe a nada por su cuenta: el
      panel se suscribe a lo que necesita la pestana abierta.
    - servidor_web.py: sirve web/ y redirige a la pagina con el namespace, los puertos
      y las unidades que arrancaron (para que el panel sepa que pestanas tienen algo).

    Se puede lanzar sola: ros2 launch my_robot_bringup unidades/nucleo.launch.py
    (el dominio ROS lo pone panel_v2.launch.py).
    """
    ns = LaunchConfiguration('ns')
    prefijo = PythonExpression(["('/' + '", ns, "'.strip('/')) if '", ns, "'.strip('/') else ''"])

    arguments = [
        DeclareLaunchArgument('ns', default_value='prometeo'),
        DeclareLaunchArgument('web_port', default_value='8082'),
        DeclareLaunchArgument('ws_port', default_value='9092'),
        DeclareLaunchArgument('cam_port', default_value='8083'),
        DeclareLaunchArgument('pagina', default_value='panel_v2.html'),
        DeclareLaunchArgument('omitir', default_value='', description='nodos que ya corren, separados por coma: no se lanzan'),
        DeclareLaunchArgument('unidades', default_value='',
                              description='unidades que arrancaron, separadas por coma'),
    ]

    # Topics del robot (con namespace) y los globales. Es un permiso, no una carga:
    # rosbridge solo suscribe a lo que el panel pide.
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
        " '/garra/pedido', '/garra/respuesta', '/camara/estado', '/monitor/topicos', '/rosout']) + ']'",
    ])

    rosbridge = Node(
        package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge_panel',
        parameters=[{
            'port': ParameterValue(LaunchConfiguration('ws_port'), value_type=int),
            'topics_glob': ParameterValue(topics, value_type=str),
            'services_glob': '[/__ninguno__]',
            'params_glob': '[/__ninguno__]',
        }],
        output='screen', condition=falta('rosbridge_panel'),
    )

    web = Node(
        package='my_robot_bringup', executable='servidor_web.py', name='servidor_web',
        arguments=[LaunchConfiguration('web_port'),
                   PathJoinSubstitution([FindPackageShare('my_robot_bringup'), 'web']),
                   LaunchConfiguration('ws_port'), ns, LaunchConfiguration('cam_port'),
                   LaunchConfiguration('pagina'), LaunchConfiguration('unidades')],
        output='screen', condition=falta('servidor_web'),
    )
    aviso = LogInfo(msg=['Panel: http://localhost:', LaunchConfiguration('web_port'),
                         '/  (namespace "', ns, '", unidades: ', LaunchConfiguration('unidades'), ')'])
    return LaunchDescription(arguments + [rosbridge, web, aviso])
