import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('gimbal_handeye_calibration'),
        'config',
        'handeye_calibrator.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Calibrator parameter file',
        ),
        DeclareLaunchArgument(
            'output_dir',
            default_value='./handeye_output',
            description='Directory for session.yaml, result.yaml and the URDF snippet',
        ),
        DeclareLaunchArgument(
            'session_file',
            default_value='',
            description='Optional explicit session YAML path (empty: <output_dir>/session.yaml)',
        ),
        Node(
            package='gimbal_handeye_calibration',
            executable='handeye_calibrator_node',
            name='gimbal_handeye_calibrator',
            output='screen',
            emulate_tty=True,
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'output_dir': LaunchConfiguration('output_dir'),
                    'session_file': LaunchConfiguration('session_file'),
                },
            ],
        ),
    ])
