from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="port_insertion_demo",
                executable="nav2_arm_node",
                name="nav2_arm_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
        ]
    )
