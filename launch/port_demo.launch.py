r"""Start MoveIt and the three demo nodes. Isaac Sim must already be playing.

    ros2 launch port_insertion_demo port_demo.launch.py

    find_truck_node --/truck_box--\
                                   port_demo_node --/joint_command--> arm
    find_port_node  --/port_pose--/
"""

from pathlib import Path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Where the camera sits on the flange: metres, and turned 180 degrees about the flange's z
    camera_on_flange_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments="--y 0.052 --z 0.033 --yaw 3.14159265 --frame-id tool0 --child-frame-id camera".split(),
    )

    find_truck_node = Node(
        package="port_insertion_demo",
        executable="find_truck_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    find_port_node = Node(
        package="port_insertion_demo",
        executable="find_port_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    port_demo_node = Node(
        package="port_insertion_demo",
        executable="port_demo_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    frame_sender_node = Node(
        package="port_insertion_demo",
        executable="frame_sender_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [camera_on_flange_node, find_port_node, find_truck_node, port_demo_node, frame_sender_node]
    )
