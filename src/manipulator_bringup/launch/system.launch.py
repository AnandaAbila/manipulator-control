import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial device path for STM32F103C8T6 (e.g., /dev/ttyUSB0 or /dev/ttyACM0)',
    )

    kinematics_share = get_package_share_directory('manipulator_kinematics')
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(kinematics_share, 'launch', 'sim.launch.py')
        )
    )

    vision_node = Node(
        package='manipulator_vision',
        executable='vision_node',
        output='screen',
    )

    serial_bridge_node = Node(
        package='manipulator_bridge',
        executable='serial_bridge_node',
        output='screen',
        parameters=[{'serial_port': LaunchConfiguration('serial_port')}],
    )

    return LaunchDescription([
        serial_port_arg,
        sim_launch,
        vision_node,
        serial_bridge_node,
    ])
