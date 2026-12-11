import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    audio = LaunchConfiguration('audio')

    return LaunchDescription([

        DeclareLaunchArgument(
            'audio',
            default_value=os.path.expanduser(
                '~/dance_ws/sandstorm.mp3'
            ),
            description='Path to the song'
        ),

        ExecuteProcess(
            cmd=[
                'ros2', 'run',
                'mentorpi_choreography', 'choreography',
                '--audio', audio,
                '--audio-device', 'plughw:CARD=Device,DEV=0',
                '--cmd-vel-topic', '/controller/cmd_vel',
                '--energy', '0.85',
                '--min-radius', '0.4',
                '--max-speed', '0.30',
                '--duty', '0.9',
                '--start'
            ],
            output='screen'
        )
    ])
