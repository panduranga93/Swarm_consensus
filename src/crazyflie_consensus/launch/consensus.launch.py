from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='crazyflie_consensus',
            executable='navigation_node',
            name='navigation_node',
            output='screen',
            emulate_tty=True
        ),
        Node(
            package='crazyflie_consensus',
            executable='guidance_node',
            name='guidance_node',
            output='screen',
            emulate_tty=True
        ),
        Node(
            package='crazyflie_consensus',
            executable='control_node',
            name='control_node',
            output='screen',
            emulate_tty=True
        )
    ])
