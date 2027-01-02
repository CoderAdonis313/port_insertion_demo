"""Open the port demo scene and the joint sliders window.

    conda activate isaac
    isaacsim --exec ~/Dev/ros2_codes/port_ws/src/port_insertion_demo/utils/open_port_demo.py

Or run it from Window > Script Editor in an open Isaac Sim (save your scene first).
"""
import asyncio
from pathlib import Path
import omni.usd

PROJECT = Path.home() / "Dev/ros2_codes/port_ws/src/port_insertion_demo"


async def open_port_demo():
    await omni.usd.get_context().open_stage_async(str(PROJECT / "scenes/port_sift_demo.usd"))
    exec((PROJECT / "utils/setup_sliders.py").read_text(), globals())
    # exec((PROJECT / "utils/show_pointcloud.py").read_text(), globals())
    for name in ("steady_joints.py", "camera_bridge.py", "ros_bridge.py", "wrench_bridge.py"):
        exec((PROJECT / "utils" / name).read_text(), {})


asyncio.ensure_future(open_port_demo())
