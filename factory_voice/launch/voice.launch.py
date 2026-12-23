import os
from factory_voice.intent import DEFAULT_MODEL
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = str(get_package_share_path('factory_voice') / 'config' / 'voice.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('llm', default_value='ollama', choices=['mock', 'ollama']),
        DeclareLaunchArgument('model', default_value=os.getenv('FACTORY_QWEN_MODEL', DEFAULT_MODEL)),
        Node(package='factory_voice', executable='mock_server', parameters=[config], output='screen'),
        Node(package='factory_voice', executable='voice_trigger', output='screen',
             parameters=[config, {'llm': LaunchConfiguration('llm'), 'model': LaunchConfiguration('model')}]),
    ])
