from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    skylandx_ros_driver_node = Node(
        package="skylandx_ros_driver",
        executable="skylandx_ros_driver_node",
        name="skylandx_ros_driver",
        output="screen",
        parameters=[
            PathJoinSubstitution(
                [
                    FindPackageShare("skylandx_ros_driver"),
                    "config",
                    "param.yaml",
                ]
            ),
        ],
    )

    return LaunchDescription([skylandx_ros_driver_node])
