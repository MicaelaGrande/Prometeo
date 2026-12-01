
"""Integrated vision launch for PROMETEO."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    EnvironmentVariable,
)
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    package_share = FindPackageShare('prometeo_yolo')
    bringup_share = FindPackageShare('my_robot_bringup')

    camera_ip = LaunchConfiguration('camera_ip')
    model_path = LaunchConfiguration('model_path')
    python_yolo = LaunchConfiguration('python_yolo')
    calibration_file = LaunchConfiguration('calibration_file')
    vision_params = LaunchConfiguration('vision_params')

    camera_fps = LaunchConfiguration('camera_fps')
    hybrid_fps = LaunchConfiguration('hybrid_fps')
    confidence = LaunchConfiguration('confidence')
    imgsz = LaunchConfiguration('imgsz')
    device = LaunchConfiguration('device')
    visualize = LaunchConfiguration('visualize')

    arguments = [

        DeclareLaunchArgument(
            'camera_ip',
            default_value='172.16.0.117',
            description='ESP32-CAM IP address'
        ),

        DeclareLaunchArgument(
            'python_yolo',
            default_value=PathJoinSubstitution([
                EnvironmentVariable('HOME'),
                '.venvs',
                'prometeo_yolo',
                'bin',
                'python3'
            ]),
            description='Python interpreter for YOLO'
        ),

        DeclareLaunchArgument(
            'model_path',
            default_value=PathJoinSubstitution([
                package_share,
                'models',
                'best.pt'
            ])
        ),

        DeclareLaunchArgument(
            'calibration_file',
            default_value=PathJoinSubstitution([
                bringup_share,
                'config',
                'calibracion_camara_ov3660.npz'
            ])
        ),

        DeclareLaunchArgument(
            'vision_params',
            default_value=PathJoinSubstitution([
                bringup_share,
                'config',
                'vision.yaml'
            ])
        ),

        DeclareLaunchArgument(
            'camera_fps',
            default_value='15.0'
        ),

        DeclareLaunchArgument(
            'hybrid_fps',
            default_value='8.0'
        ),

        DeclareLaunchArgument(
            'confidence',
            default_value='0.40'
        ),

        DeclareLaunchArgument(
            'imgsz',
            default_value='640'
        ),

        DeclareLaunchArgument(
            'device',
            default_value='cpu'
        ),

        DeclareLaunchArgument(
            'visualize',
            default_value='true'
        ),
    ]

    # Camera bridge: Ubuntu system Python.

    camera_bridge = ExecuteProcess(
        cmd=[
            '/usr/bin/python3',
            '/opt/ros/jazzy/bin/ros2',
            'run',
            'prometeo_camera_bridge',
            'camera_bridge',
            '--ros-args',

            '-p',
            ['stream_url:=http://', camera_ip, '/stream'],

            '-p',
            ['max_fps:=', camera_fps],

            '-p',
            ['calibration_file:=', calibration_file],
        ],
        name='camera_bridge',
        output='screen',
        additional_env={
            'PATH': '/opt/ros/jazzy/bin:/usr/bin:/bin',
        }
    )

    # Hybrid node: dedicated YOLO virtual environment.

    hybrid_node = ExecuteProcess(
        cmd=[
            python_yolo,
            '-m',
            'prometeo_yolo.hybrid_node',

            '--ros-args',

            '--params-file',
            vision_params,

            '-p',
            ['model_path:=', model_path],

            '-p',
            ['yolo_device:=', device],

            '-p',
            ['yolo_confidence:=', confidence],

            '-p',
            ['yolo_imgsz:=', imgsz],

            '-p',
            ['max_fps:=', hybrid_fps],

            '-p',
            'association_iou:=0.30',

            '-p',
            'green_recovery_enabled:=true',

            '-p',
            'recovery_padding:=0.20',

            '-r',
            '__node:=hybrid_node',

            '-r',
            '/vision/detections:=/hybrid/detections',

            '-r',
            '/vision/annotated:=/hybrid/annotated',

            '-r',
            '/vision/markers:=/hybrid/markers',

            '-r',
            '/vision/cubes/red:=/hybrid/cubes/red',

            '-r',
            '/vision/cubes/blue:=/hybrid/cubes/blue',

            '-r',
            '/vision/cubes/green:=/hybrid/cubes/green',
        ],
        name='hybrid_node',
        output='screen'
    )

    # Optional visualization using Ubuntu Python.

    visualization = ExecuteProcess(
        cmd=[
            '/usr/bin/python3',
            '/opt/ros/jazzy/lib/rqt_image_view/rqt_image_view',
        ],
        name='hybrid_visualization',
        output='screen',
        condition=IfCondition(visualize),
        additional_env={
            'PATH': '/opt/ros/jazzy/bin:/usr/bin:/bin',
        }
    )

    return LaunchDescription(
        arguments + [
            camera_bridge,
            hybrid_node,
            visualization,
        ]
    )

