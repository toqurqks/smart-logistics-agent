from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    root = get_package_share_path('factory_voice')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root / 'launch/voice.launch.py'))),
        Node(package='factory_voice', executable='voice_stt', output='screen',
             parameters=[str(root / 'config/voice.yaml')]),
        Node(package='factory_voice', executable="voice_monitor", output="screen", on_exit=[Shutdown()]),
    ])
