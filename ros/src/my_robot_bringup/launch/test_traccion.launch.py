from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Panel del firmware de TEST DE TRACCION (firmware/micro_ros/main/main_test_traccion.c).

        ros2 launch my_robot_bringup test_traccion.launch.py

    Abrir http://localhost:8084 (o http://<ip-de-esta-compu>:8084). Funciona sin internet.
    Puertos: 8084 pagina, 9094 rosbridge. No choca con test_motores (8081/9091), el panel
    (8082/9092/8083) ni el dashboard (8080/9090).

    Teclas: W/S/A/D manejar, Q/E velocidad lineal, Z/C velocidad angular, ESPACIO parar.

    Arranca tambien traccion_tuner.py (tuner:=false para no): las ganancias del lazo de rpm como
    parametros de ROS (ros2 param set /traccion_tuner kp 0.003, o rqt_reconfigure).
    Este rosbridge solo puede publicar cmd_vel, rumbo_cero, imu/calibrar, motores/liberar y pid/set
    (el panel cambia las ganancias directo; traccion_tuner.py toma esos cambios).
    """
    web_dir = PathJoinSubstitution([FindPackageShare('my_robot_bringup'), 'web'])

    arguments = [
        DeclareLaunchArgument('web_port', default_value='8084', description='puerto de la pagina'),
        DeclareLaunchArgument('ws_port', default_value='9094', description='puerto de rosbridge'),
        DeclareLaunchArgument('tuner', default_value='true',
                              description='arrancar traccion_tuner.py (ganancias como parametros)'),
    ]

    rosbridge = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_test_traccion',
        parameters=[{
            'port': ParameterValue(LaunchConfiguration('ws_port'), value_type=int),
            'topics_glob': '[/prometeo/cmd_vel,/prometeo/traccion_test/ruedas,/prometeo/traccion_test/rumbo,'
                           '/prometeo/traccion_test/estado,/prometeo/traccion_test/rumbo_cero,'
                           '/prometeo/imu/calibrar,/prometeo/motores/liberar,'
                           '/prometeo/traccion_test/pid/set,/prometeo/traccion_test/pid/actual]',
            'services_glob': '[/prometeo/__ninguno__]',
            'params_glob': '[/prometeo/__ninguno__]',
        }],
        output='screen',
    )

    # La raiz redirige al panel (la carpeta web tiene otras paginas)
    servidor = (
        'import sys, functools, http.server as h\n'
        'class H(h.SimpleHTTPRequestHandler):\n'
        '    def do_GET(self):\n'
        '        if self.path.split("?")[0] in ("", "/", "/index.html"):\n'
        '            self.send_response(302)\n'
        '            self.send_header("Location", "/traccion.html?ws=" + sys.argv[3])\n'
        '            self.end_headers()\n'
        '        else:\n'
        '            super().do_GET()\n'
        'h.test(HandlerClass=functools.partial(H, directory=sys.argv[2]), port=int(sys.argv[1]))\n'
    )
    web = ExecuteProcess(
        cmd=['python3', '-c', servidor, LaunchConfiguration('web_port'), web_dir,
             LaunchConfiguration('ws_port')],
        output='screen',
    )

    tuner = Node(
        package='my_robot_bringup',
        executable='traccion_tuner.py',
        name='traccion_tuner',
        output='screen',
        condition=IfCondition(LaunchConfiguration('tuner')),
    )

    aviso = LogInfo(msg=['Panel: http://localhost:', LaunchConfiguration('web_port'),
                         '/  (rosbridge en el puerto ', LaunchConfiguration('ws_port'), ')'])

    return LaunchDescription(arguments + [rosbridge, web, tuner, aviso])
