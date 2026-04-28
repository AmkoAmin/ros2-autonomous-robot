from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    serial_port = LaunchConfiguration("serial_port")
    serial_baud = LaunchConfiguration("serial_baud")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "serial_port",
                default_value="/dev/ttyACM0",
                description="Serial device for Hokuyo URG laser",
            ),
            DeclareLaunchArgument(
                "serial_baud",
                default_value="115200",
                description="Baud rate for Hokuyo URG laser serial connection",
            ),
            Node(
                package="urg_node",
                executable="urg_node_driver",
                name="urg_node",
                output="screen",
                parameters=[
                    {
                        "serial_port": serial_port,
                        "serial_baud": serial_baud,
                    }
                ],
                remappings=[
                    ("scan", "scan_filtered"),
                ],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="robot_to_laser",
                arguments=[
                    "0.12",
                    "0",
                    "0.16",
                    "0",
                    "0",
                    "0",
                    "1",
                    "base_link",
                    "laser",
                ],
            ),
        ]
    )
