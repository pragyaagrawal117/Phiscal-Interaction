from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Directories
    lerobot_dir = get_package_share_directory('lerobot')
    python_controllers_dir = get_package_share_directory('python_controllers')

    # URDF path
    urdf_file = os.path.join(lerobot_dir, 'urdf', 'lerobot.urdf')
    if not os.path.exists(urdf_file):
        print(f"ERROR: URDF file not found at {urdf_file}")

    with open(urdf_file, 'r') as f:
        robot_description_content = f.read()

    # RViz config
    rviz_config_file = os.path.join(lerobot_dir, 'launch', 'workspace_plotter.rviz')
    if not os.path.exists(rviz_config_file):
        print(f"WARNING: RViz config not found at {rviz_config_file}, default view will be used")

    return LaunchDescription([
        # Robot state publisher (URDF -> TFs)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description_content}],
            output='screen'
        ),

        # Workspace plotter node (publishes points)
        Node(
            package='python_controllers',
            executable='workspace_plotter',
            name='workspace_plotter_node',
            output='screen'
        ),

        # Example trajectory node (moves joints)
        Node(
            package='python_controllers',
            executable='example_pos_traj',
            name='example_trajectory_node',
            output='screen'
        ),

        # RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file],
            output='screen'
        )
    ])