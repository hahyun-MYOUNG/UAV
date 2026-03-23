from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(
            package='uav_control_research',
            executable='mpc_controller_node',
            name='mpc_controller_node',
            output='screen',
        )
    ])
