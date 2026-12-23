from glob import glob
from setuptools import setup

setup(
    name='factory_voice', version='0.1.0', packages=['factory_voice'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/factory_voice']),
        ('share/factory_voice', ['package.xml']),
        ('share/factory_voice/launch', glob('launch/*.launch.py')),
        ('share/factory_voice/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'], tests_require=['pytest'],
    entry_points={'console_scripts': [
        'voice_trigger = factory_voice.nodes:trigger',
        'voice_text = factory_voice.nodes:text',
        'mock_server = factory_voice.nodes:server',
        'voice_stt = factory_voice.audio:main',
        'voice_monitor = factory_voice.monitor:main',
    ]},
)
