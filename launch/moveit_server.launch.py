# launch/moveit_sim.launch.py
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    urdf = Path(get_package_share_directory("ur_description")) / "urdf" / "ur.urdf.xacro"
    cfg = (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config")
        .robot_description(str(urdf), {"name": "ur", "ur_type": "ur5e"})
        .robot_description_semantic(str(Path("srdf") / "ur.srdf.xacro"), {"name": "ur"})
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    sim = {"use_sim_time": True}
    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[cfg.robot_description, sim, {"publish_frequency": 100.0}],
            ),
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                output="screen",
                parameters=[cfg.to_dict(), sim],
            ),
        ]
    )
