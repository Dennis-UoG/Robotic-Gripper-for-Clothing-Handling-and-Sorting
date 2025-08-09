import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 1. Declare launch arguments
    declare_tf02_port_arg = DeclareLaunchArgument(
        'tf02_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for the TF02 LiDAR sensor.'
    )

    declare_dynamixel_port_arg = DeclareLaunchArgument(
        'dynamixel_port',
        default_value='COM5', # Note: This is a Windows-style port. For Linux, use e.g., /dev/ttyUSB1
        description='Serial port for the Dynamixel motor.'
    )

    declare_anyskin_port_arg = DeclareLaunchArgument(
        'anyskin_port',
        default_value='/dev/ttyACM0',
        description='Serial port for the AnySkin sensor.'
    )

    # 2. Define Nodes
    # Note: This assumes 'tf02_driver_node' has been converted to ROS2 and is an executable in this package.
    tf02_driver_node = Node(
        package='gripper_control',
        executable='tf02_driver_node',
        name='tf02_driver_node',
        output='screen',
        parameters=[{'port': LaunchConfiguration('tf02_port')}]
    )

    # Dynamixel Driver Node (C++) - Already converted
    dynamixel_driver_node = Node(
        package='gripper_control',
        executable='dynamixel_driver_node',
        name='dynamixel_driver_node',
        output='screen',
        parameters=[{'port': LaunchConfiguration('dynamixel_port')}]
    )

    # Note: This assumes 'gripper_control_node.py' has been converted to ROS2 and installed as an executable.
    gripper_control_node = Node(
        package='gripper_control',
        executable='gripper_control_node.py',
        name='gripper_control_node',
        output='screen',
        parameters=[{'anyskin_port': LaunchConfiguration('anyskin_port')}]
    )

    # 3. Create the LaunchDescription and add actions
    return LaunchDescription([
        declare_tf02_port_arg,
        declare_dynamixel_port_arg,
        declare_anyskin_port_arg,
        tf02_driver_node,
        dynamixel_driver_node,
        gripper_control_node
    ])