from launch import LaunchDescription
from launch_ros.actions import Node

from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression

def falta(nombre):
    """Solo se lanza si `nombre` no esta en omitir (lo que panel_v2.launch.py vio ya corriendo)."""
    return IfCondition(PythonExpression(
        ["'", nombre, "' not in '", LaunchConfiguration('omitir'), "'.split(',')"]))


def generate_launch_description():
    """Unidad DIAGNOSTICO (pestana "Topics"): el monitor de todos los topics.

    Se suscribe a TODO lo que hay en la red, asi que es de lo mas caro del panel. Con
    nice 15 para que no le saque CPU a la camara ni a la vision. Si no se esta depurando,
    monitor:=false.
    """
    return LaunchDescription([
        DeclareLaunchArgument('omitir', default_value='', description='nodos que ya corren, separados por coma: no se lanzan'),
        Node(package='my_robot_bringup', executable='monitor_topicos.py', name='monitor_topicos',
             output='screen', prefix='nice -n 15',
             condition=falta('monitor_topicos')),
    ])
