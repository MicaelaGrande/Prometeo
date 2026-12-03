from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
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
    """Unidad CAMARA (pestana "Camara"): la ESP32-CAM.

    - buscar_camara.py: la busca en la red (primero camara_ip, el hotspot; si no, en todas
      las redes de esta compu por la MAC) y arranca camera_bridge (/camera/image_raw).
    - camara_panel.py: le pasa el video al panel (prefiere la imagen de vision con recuadros).
    - estado_camara.py: mira el hotspot (/camara/estado).
    """
    arguments = [
        DeclareLaunchArgument('omitir', default_value='', description='nodos que ya corren, separados por coma: no se lanzan'),
        DeclareLaunchArgument('camara_ip', default_value='192.168.4.1',
                              description='IP fija del hotspot de la ESP32-CAM; se prueba primero'),
        DeclareLaunchArgument('camara_mac', default_value='d4:e9:f4:8a:b6:69',
                              description="MAC de nuestra ESP32-CAM ('' = cualquier camara)"),
        DeclareLaunchArgument(
            'calibracion',
            default_value=PathJoinSubstitution([FindPackageShare('my_robot_bringup'), 'config',
                                                'calibracion_camara_ov3660.npz'])),
        DeclareLaunchArgument('cam_port', default_value='8083', description='puerto del video'),
        DeclareLaunchArgument('camara_estado_url', default_value='http://192.168.4.1:81/status'),
    ]
    buscar = ExecuteProcess(
        cmd=['ros2', 'run', 'my_robot_bringup', 'buscar_camara.py',
             ['camara_ip:=', LaunchConfiguration('camara_ip')],
             ['camara_mac:=', LaunchConfiguration('camara_mac')],
             ['calibracion:=', LaunchConfiguration('calibracion')]],
        output='screen', condition=falta('buscar_camara'))
    camara_panel = Node(
        package='my_robot_bringup', executable='camara_panel.py', name='camara_panel',
        parameters=[{'puerto': ParameterValue(LaunchConfiguration('cam_port'), value_type=int)}],
        output='screen', condition=falta('camara_panel'))
    estado = Node(
        package='my_robot_bringup', executable='estado_camara.py', name='estado_camara',
        parameters=[{'url': LaunchConfiguration('camara_estado_url')}], output='screen',
        condition=falta('estado_camara'))
    return LaunchDescription(arguments + [buscar, camara_panel, estado])
