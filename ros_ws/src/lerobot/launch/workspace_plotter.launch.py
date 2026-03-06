
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        # Launch the workspace publisher node
        Node(
            package='python_controllers',
            executable='workspace_plotter',
            name='workspace_plotter_node',
            output='screen'
        ),
        # Launch RViz automatically
        ExecuteProcess(
            cmd=['rviz2', '-d', '/path/to/your/rviz/config.rviz'],
            output='screen'
        )
    ])