from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    move_arm_via_jt_angles = Node(
        package="port_insertion_demo",
        executable="move_jt_angles_node",
        name="move_jt_angles_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    move_arm_via_jt_pos = Node(
        package="port_insertion_demo",
        executable="move_jt_pos_node",
        name="move_jt_pos_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription([
        # move_arm_via_jt_angles
        move_arm_via_jt_pos,
    ])
