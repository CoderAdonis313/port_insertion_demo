from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    move_arm_node = Node(
        package='port_insertion_demo',
        executable='move_arm_node',
        name='move_arm_node',
        output='screen'
    )

    return LaunchDescription([
        move_arm_node
    ])