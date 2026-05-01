"""
Full-stack launch: MoveIt + QArm real hardware.

Starts (in order):
  1. Robot State Publisher (URDF/SRDF from quanser_moveit_config)
  2. MoveIt move_group
  3. RViz with MoveIt plugin
  4. qarm_hardware — physical robot interface
  5. moveit_qarm_bridge — FollowJointTrajectory server + joint-state remapping

Does NOT start ros2_control or spawn controllers; the bridge replaces that role.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    moveit_pkg = get_package_share_directory('quanser_moveit_config')

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_pkg, 'launch', 'rsp.launch.py')))

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_pkg, 'launch', 'move_group.launch.py')))

    moveit_rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_pkg, 'launch', 'moveit_rviz.launch.py')))

    qarm_hardware = Node(
        package='qarm_nodes',
        executable='qarm_hardware',
        name='qarm_hardware',
        output='screen',
    )

    moveit_bridge = Node(
        package='qarm_nodes',
        executable='moveit_qarm_bridge',
        name='moveit_qarm_bridge',
        output='screen',
    )

    return LaunchDescription([
        rsp,
        move_group,
        moveit_rviz,
        qarm_hardware,
        moveit_bridge,
    ])
