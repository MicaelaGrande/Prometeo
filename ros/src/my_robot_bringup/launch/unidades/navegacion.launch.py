from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from launch.conditions import IfCondition
from launch.substitutions import PythonExpression

def falta(nombre):
    """Solo se lanza si `nombre` no esta en omitir (lo que panel_v2.launch.py vio ya corriendo)."""
    return IfCondition(PythonExpression(
        ["'", nombre, "' not in '", LaunchConfiguration('omitir'), "'.split(',')"]))


def generate_launch_description():
    """Unidad NAVEGACION (pestana "Navegacion"): la autonomia.

    El relanzador abre autonomia.launch.py (detector, mover, mapeo, Decision y la llave)
    y la vuelve a abrir con el boton Reiniciar del panel. No lanzar autonomia.launch.py
    aparte: quedarian los nodos repetidos.

    Sin esta unidad no hay llave de modo: el panel no puede pasar a automatico ni
    manejar (el selector tambien vive en autonomia.launch.py).
    """
    ns = LaunchConfiguration('ns')
    arguments = [
        DeclareLaunchArgument('ns', default_value='prometeo'),
        DeclareLaunchArgument('omitir', default_value='', description='nodos que ya corren, separados por coma: no se lanzan'),
        DeclareLaunchArgument('sin_brazo', default_value='true',
                              description='true: Decision hace de cuenta que agarro el cubo'),
    ]
    relanzador = Node(
        package='my_robot_bringup', executable='relanzador_autonomia.py',
        name='relanzador_autonomia', namespace=ns,
        parameters=[{'ns': ns,
                     'sin_brazo': ParameterValue(LaunchConfiguration('sin_brazo'), value_type=bool)}],
        output='screen', condition=falta('relanzador_autonomia'))
    return LaunchDescription(arguments + [relanzador])
