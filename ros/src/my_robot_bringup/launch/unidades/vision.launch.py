from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from launch.conditions import IfCondition

def falta(nombre):
    """Solo se lanza si `nombre` no esta en omitir (lo que panel_v2.launch.py vio ya corriendo)."""
    return IfCondition(PythonExpression(
        ["'", nombre, "' not in '", LaunchConfiguration('omitir'), "'.split(',')"]))


def generate_launch_description():
    """Unidad VISION (dentro de la pestana "Camara"): detecta flechas, cubos y zonas.

    Necesita la unidad camara. Es la parte mas pesada: apagarla (vision:=false) libera la
    CPU mas que cualquier otra cosa. Incluye distancias_a_range, que solo le sirve a
    vision (mide la distancia a la pared con /ultrasonido/frente, config/vision.yaml).
    """
    ns = LaunchConfiguration('ns')
    prefijo = PythonExpression(["('/' + '", ns, "'.strip('/')) if '", ns, "'.strip('/') else ''"])
    arguments = [DeclareLaunchArgument('ns', default_value='prometeo'),
        DeclareLaunchArgument('omitir', default_value='', description='nodos que ya corren, separados por coma: no se lanzan'),]
    vision = Node(
        package='huggin_vision', executable='object_recognition', name='vision_node',
        namespace=ns,   # pan_topic (camara/cmd) queda en /prometeo/camara/cmd, como la ESP32
        parameters=[PathJoinSubstitution([FindPackageShare('my_robot_bringup'), 'config',
                                          'vision.yaml'])],
        output='screen', condition=falta('vision_node'))
    # /prometeo/distancias -> /ultrasonido/izq, /der, /frente (Range, en metros)
    distancias = Node(package='prometeo_sensores', executable='distancias_a_range',
                      remappings=[('/distancias', [prefijo, '/distancias'])],
                      condition=falta('distancias_a_range'))
    return LaunchDescription(arguments + [vision, distancias])
