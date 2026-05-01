from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    hardware = Node(
        package='qarm_nodes',
        executable='qarm_hardware',
        name='Hardware',
        output='screen',
    )

    teleop = Node(
        package='qarm_nodes',
        executable='teleop_node',
        name='Teleop',
        output='screen',
    )

    return LaunchDescription([
        hardware,
        teleop,
    ])
