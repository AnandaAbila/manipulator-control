import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory('arm_4dof_description')
    xacro_file = os.path.join(desc_share, 'urdf', 'arm_4dof.urdf.xacro')
    rviz_config = os.path.join(desc_share, 'rviz', 'arm_view.rviz')

    robot_description_xml = subprocess.check_output(
        ['xacro', xacro_file]
    ).decode('utf-8')

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_xml}],
    )

    kinematics_node = Node(
        package='manipulator_kinematics',
        executable='kinematics_node',
        output='screen',
    )

    rviz_args = ['-d', rviz_config] if os.path.exists(rviz_config) else []
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=rviz_args,
    )

    return LaunchDescription([
        robot_state_publisher_node,
        kinematics_node,
        rviz2_node,
    ])
