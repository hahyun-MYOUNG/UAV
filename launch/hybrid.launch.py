from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(
            package='uav_control_research',
            executable='hybrid_supervisor_node',
            name='hybrid_supervisor_node',
            output='screen',
        )
    ])
