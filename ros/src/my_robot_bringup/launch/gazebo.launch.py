
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration

def generate_launch_description():

    bringup_pkg_path = get_package_share_directory('my_robot_bringup')
    description_pkg_path = get_package_share_directory('robot_description')

    arguments = [
        DeclareLaunchArgument(
            "xacro_file",
            default_value='urdf/my_robot.urdf.xacro',
            description='Path to robot robot xacro file'
        ),
        DeclareLaunchArgument(
            "world_name",
            default_value="square_room",
            description="world name",
        ),
        DeclareLaunchArgument(
            "joystick",
            default_value="true",
            description="false para no arrancar el joystick (lo arranca panel.launch.py)",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value="gazebo.rviz",
            description="rviz config file to use"
        )
    ]

    # --- RViz2: visualiza robot, pointcloud y odometría ---

    rviz_config_file = PathJoinSubstitution([bringup_pkg_path, 'config', LaunchConfiguration('rviz_config')])
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # Robot Model and TF publisher

    tf_node = IncludeLaunchDescription(
        PathJoinSubstitution([ description_pkg_path, 'launch', 'model.launch.py' ]),
        launch_arguments={'xacro_file': LaunchConfiguration('xacro_file')}.items(),
    )

    ros_control = IncludeLaunchDescription(
        PathJoinSubstitution(
            [
                get_package_share_directory('teleop_twist_joy'),
                'launch',
                'teleop-launch.py'
            ]
        ),
        launch_arguments={
            'joy_config': 'xbox',  # Replace with your own world file
        }.items(),
        # Con el panel (T11) el joystick lo arranca panel.launch.py y pasa por el selector:
        # usar joystick:=false aca para que no haya dos.
        condition=IfCondition(LaunchConfiguration('joystick')),
    )

    gazebo_nodes = IncludeLaunchDescription(
        PathJoinSubstitution([bringup_pkg_path, 'launch', 'gz.launch.py']),
        launch_arguments={
            'world_name': LaunchConfiguration('world_name'),  # Replace with your own world file
        }.items(),
    )

    # Reemplaza al ESP32: convierte los rayos de Gazebo en /distancias
    hcsr04_sim = Node(
        package='my_robot_bringup',
        executable='hcsr04_sim.py',
        parameters=[
            PathJoinSubstitution([bringup_pkg_path, 'config', 'hcsr04.yaml']),
            {'use_sim_time': True},
        ],
        output='screen',
    )

    # Publica un sensor_msgs/Range por ultrasonido (mismo nodo que el robot real)
    distancias_a_range = Node(
        package='prometeo_sensores',
        executable='distancias_a_range',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # Reemplaza a la IMU de la ESP32: convierte la IMU de Gazebo en /imu/angulo e /imu/estado
    imu_sim = Node(
        package='my_robot_bringup',
        executable='imu_sim.py',
        parameters=[
            PathJoinSubstitution([bringup_pkg_path, 'config', 'imu_sim.yaml']),
            {'use_sim_time': True},
        ],
        output='screen',
    )

    # Reemplaza a los encoders de la ESP32: convierte /odom de Gazebo en /velocidad_ruedas
    ruedas_sim = Node(
        package='my_robot_bringup',
        executable='ruedas_sim.py',
        parameters=[
            PathJoinSubstitution([bringup_pkg_path, 'config', 'ruedas_sim.yaml']),
            {'use_sim_time': True},
        ],
        output='screen',
    )

    # PROVISORIO: imita el centrado y el freno de la ESP32 (ver provisorio_bajo_nivel_sim).
    # Sin este nodo, Gazebo no recibe ordenes: bridge.yaml escucha /cmd_vel_corregido.
    centrado_simulado = Node(
        package='provisorio_bajo_nivel_sim',
        executable='centrado_simulado',
        parameters=[
            PathJoinSubstitution([
                get_package_share_directory('provisorio_bajo_nivel_sim'),
                'config', 'centrado_simulado.yaml']),
            {'use_sim_time': True},
        ],
        output='screen',
    )

    return LaunchDescription(
        arguments
        + [
            rviz_node,
            tf_node,
            gazebo_nodes,
            hcsr04_sim,
            distancias_a_range,
            imu_sim,
            ruedas_sim,
            centrado_simulado,  # PROVISORIO
            ros_control,
        ]
    )
