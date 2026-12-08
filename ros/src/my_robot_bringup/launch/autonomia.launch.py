import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Categoria A: todo lo que tiene memoria del recorrido por el laberinto.

    Lo abre (y lo vuelve a abrir con el boton Reiniciar del panel) el nodo
    relanzador_autonomia, que arranca panel.launch.py. Relanzarlo = empezar de cero:
    la libreta vacia, Decision sin cubos hechos y la llave en MANUAL.

    Arranca:
      - detector_lugares: avisa curvas, bifurcaciones y callejones (/navegacion/lugar)
      - mover:            atiende /mover (avanzar, girar) y publica cmd_vel_auto
      - mapeo:            la libreta, y Exploracion cuando no hay flecha
      - nodo_decision:    elige la salida con las flechas (Natasha)
      - garra_manual:     (con sin_brazo:=false) atiende /brazo: espera los botones
                          Listo / No pude del panel, la garra la mueven los operadores
      - selector_modo:    la llave MANUAL -> AUTO -> TERMINADO (de una sola via). Deja
                          pasar el panel y el joystick en MANUAL y cmd_vel_auto en AUTO.

    NO arranca el panel, la camara ni vision: no guardan nada del recorrido, asi que no
    hace falta reiniciarlos. El robot no se mueve solo hasta pasar la llave a automatico.

    No hace falta lanzarlo a mano: lo abre panel.launch.py (a traves del relanzador).
    Robot real (topics en /prometeo):
        ros2 launch my_robot_bringup panel.launch.py
    Gazebo (topics sin namespace):
        ros2 launch my_robot_bringup gazebo.launch.py world_name:=laberinto joystick:=false
        ros2 launch my_robot_bringup panel.launch.py ns:=/
    A mano (sin el panel, por ejemplo para probar):
        ros2 launch my_robot_bringup autonomia.launch.py
    """
    ns = LaunchConfiguration('ns')
    # "/prometeo" o "" segun el namespace, igual que en panel.launch.py
    # ns:=/ (o '' desde otro launch) = sin namespace, como en Gazebo
    prefijo = PythonExpression(["('/' + '", ns, "'.strip('/')) if '", ns, "'.strip('/') else ''"])
    # En Gazebo (sin namespace) el reloj es el de la simulacion
    sim = ParameterValue(PythonExpression(["'", ns, "'.strip('/') == ''"]), value_type=bool)
    reloj = {'use_sim_time': sim}
    # Tiempos de la partida (por ejemplo, cuanto se espera la garra a mano)
    partida = os.path.join(get_package_share_directory('my_robot_bringup'),
                           'config', 'partida.yaml')
    # Medidas fijas del robot (las usa el mover)
    robot = os.path.join(get_package_share_directory('my_robot_bringup'),
                         'config', 'robot.yaml')

    arguments = [
        DeclareLaunchArgument('ns', default_value='prometeo',
                              description="namespace del robot: 'prometeo' (real) o '/' (Gazebo, sin namespace)"),
        DeclareLaunchArgument('sin_brazo', default_value='true',
                              description='true: Decision hace de cuenta que agarro el cubo. '
                                          'false: garra a mano (garra_manual + botones del panel)'),
    ]

    nodos = [
        # El detector anota los lugares con la posicion de laberinto de /mover, no con
        # /odom: las ruedas patinan (y el robot real no publica /odom).
        Node(package='prometeo_navigation', executable='detector_lugares', namespace=ns,
             parameters=[reloj], remappings=[('odom', 'odom_laberinto')], output='screen'),
        Node(package='prometeo_navigation', executable='mover', namespace=ns,
             parameters=[reloj, partida, robot], output='screen'),
        Node(package='prometeo_navigation', executable='mapeo', namespace=ns,
             parameters=[reloj, partida], output='screen'),
        # Decision escucha /prometeo/modo_actual y /prometeo/freno_operador escritos fijos:
        # en Gazebo se remapean a los del selector sin namespace.
        Node(package='prometeo_decision', executable='nodo_decision',
             parameters=[reloj, partida, {
                 'sin_brazo': ParameterValue(LaunchConfiguration('sin_brazo'), value_type=bool),
                 'topic_seguridad': [prefijo, '/seguridad_habilitada'],
             }],
             remappings=[
                 ('/prometeo/modo_actual', [prefijo, '/modo_actual']),
                 ('/prometeo/freno_operador', [prefijo, '/freno_operador']),
             ],
             output='screen'),
        # Garra a mano: atiende /brazo y espera los botones Listo / No pude del panel
        Node(package='prometeo_decision', executable='garra_manual',
             parameters=[reloj, partida], output='screen',
             condition=UnlessCondition(LaunchConfiguration('sin_brazo'))),
    ]

    # El selector con la llave (venia de panel.launch.py). Esta aca porque la llave tiene
    # que volver a MANUAL cada vez que se relanza el recorrido. Manda directo a la ESP32
    # (cmd_vel), que frena y se centra sola.
    selector = Node(package='prometeo_navigation', executable='selector_modo', namespace=ns,
                    output='screen')
    return LaunchDescription(arguments + nodos + [selector])
