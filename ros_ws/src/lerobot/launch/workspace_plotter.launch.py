from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Package directories
    lerobot_dir = get_package_share_directory('lerobot')
    
    # Path to your URDF / YAML
    urdf_file = os.path.join(lerobot_dir, 'urdf', 'lerobot.urdf')
    
    return LaunchDescription([
        # Robot state publisher / hardware node
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': open(urdf_file).read()}],
            output='screen'
        ),
        # Workspace point publisher
        Node(
            package='python_controllers',
            executable='workspace_plotter',
            name='workspace_plotter_node',
            output='screen'
        ),
        # Launch RViz with your config
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(lerobot_dir, 'launch', 'workspace_plotter.rviz')],
            output='screen'
        )
    ])