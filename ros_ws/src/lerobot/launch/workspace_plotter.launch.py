from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='python_controllers',            # your package name
            executable='workspace_plotter',  # matches the entry point in setup.py
            name='workspace_plotter_node',
            output='screen',
            emulate_tty=True
        )
    ])

