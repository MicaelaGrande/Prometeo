from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from launch.conditions import IfCondition
from launch.substitutions import PythonExpression

def falta(nombre):
    """Solo se lanza si `nombre` no esta en omitir (lo que panel_v2.launch.py vio ya corriendo)."""
    return IfCondition(PythonExpression(
        ["'", nombre, "' not in '", LaunchConfiguration('omitir'), "'.split(',')"]))


def generate_launch_description():
    """Unidad JOYSTICK (pestana "Manual"): control Xbox.

    game_controller_node lee el control, teleop_twist_joy lo convierte en cmd_vel_joy (pasa
    por el selector) y joystick_modo mira los botones de modo y freno (config/joystick_xbox.yaml).
    """
    ns = LaunchConfiguration('ns')
    config = PathJoinSubstitution([FindPackageShare('my_robot_bringup'), 'config',
                                   'joystick_xbox.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('ns', default_value='prometeo'),
        DeclareLaunchArgument('omitir', default_value='', description='nodos que ya corren, separados por coma: no se lanzan'),
        Node(package='joy', executable='game_controller_node', namespace=ns, parameters=[config],
             condition=falta('game_controller_node')),
        Node(package='teleop_twist_joy', executable='teleop_node', namespace=ns,
             name='teleop_twist_joy_node', parameters=[config],
             remappings=[('cmd_vel', 'cmd_vel_joy')], condition=falta('teleop_twist_joy_node')),
        Node(package='prometeo_navigation', executable='joystick_modo', namespace=ns,
             parameters=[config], condition=falta('joystick_modo')),
    ])
