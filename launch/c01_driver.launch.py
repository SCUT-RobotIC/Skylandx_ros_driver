from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    c01_driver_node = Node(
        package="c01_driver",
        executable="c01_driver_node",
        name="c01_driver",
        output="screen",
        parameters=[
            PathJoinSubstitution(
                [
                    FindPackageShare("c01_driver"),
                    "config",
                    "param.yaml",
                ]
            ),
        ],
    )

    return LaunchDescription([c01_driver_node])
