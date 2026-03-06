from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get package directories
    lerobot_dir = get_package_share_directory('lerobot')
    
    # Path to your URDF or XACRO
    urdf_file = os.path.join(lerobot_dir, 'urdf', 'lerobot.urdf')
    
    # Make sure the file exists
    if not os.path.exists(urdf_file):
        print(f"ERROR: URDF file not found at {urdf_file}")
    
    # Read URDF content
    with open(urdf_file, 'r') as f:
        robot_description_content = f.read()

    return LaunchDescription([
        # Robot state publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description_content}],
            output='screen'
        ),
        # Workspace plotter node
        Node(
            package='python_controllers',
            executable='workspace_plotter',
            name='workspace_plotter_node',
            output='screen'
        ),
        # RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(lerobot_dir, 'launch', 'workspace_plotter.rviz')],
            output='screen'
        )
    ])