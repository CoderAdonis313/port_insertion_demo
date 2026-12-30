"""Publish the wrist camera to ROS 2.

    /camera/points        depth as 3D points
    /camera/color         colour image
    /camera/camera_info   lens values (focal length, image centre)

Run it in the open Isaac Sim after ros_bridge.py: Window > Script Editor, open this file, Run.
Running it again replaces the old camera bridge.
"""
import omni.graph.core as og
import omni.usd

CAMERA = "/World/ur5e/wrist_3_link/rsd455/RSD455/Camera_Pseudo_Depth"
GRAPH_PATH = "/World/CameraBridge"

stage = omni.usd.get_context().get_stage()
if stage.GetPrimAtPath(GRAPH_PATH):
    stage.RemovePrim(GRAPH_PATH)

keys = og.Controller.Keys
og.Controller.edit(
    {"graph_path": GRAPH_PATH, "evaluator_name": "execution"},
    {
        keys.CREATE_NODES: [
            ("Tick", "omni.graph.action.OnPlaybackTick"),
            ("SmallImage", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
            ("Points", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ("BigImage", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
            ("Color", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ("Info", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
        ],
        keys.CONNECT: [
            ("Tick.outputs:tick", "SmallImage.inputs:execIn"),
            ("SmallImage.outputs:execOut", "Points.inputs:execIn"),
            ("SmallImage.outputs:renderProductPath", "Points.inputs:renderProductPath"),
            ("Tick.outputs:tick", "BigImage.inputs:execIn"),
            ("BigImage.outputs:execOut", "Color.inputs:execIn"),
            ("BigImage.outputs:renderProductPath", "Color.inputs:renderProductPath"),
            ("BigImage.outputs:execOut", "Info.inputs:execIn"),
            ("BigImage.outputs:renderProductPath", "Info.inputs:renderProductPath"),
        ],
        keys.SET_VALUES: [
            ("SmallImage.inputs:cameraPrim", CAMERA),
            ("SmallImage.inputs:width", 320),
            ("SmallImage.inputs:height", 200),
            ("Points.inputs:type", "depth_pcl"),
            ("Points.inputs:topicName", "camera/points"),
            ("Points.inputs:frameId", "camera"),
            ("Points.inputs:frameSkipCount", 9),
            ("BigImage.inputs:cameraPrim", CAMERA),
            ("BigImage.inputs:width", 1280),
            ("BigImage.inputs:height", 800),
            ("Color.inputs:type", "rgb"),
            ("Color.inputs:topicName", "camera/color"),
            ("Color.inputs:frameId", "camera"),
            ("Color.inputs:frameSkipCount", 9),
            ("Info.inputs:topicName", "camera/camera_info"),
            ("Info.inputs:frameId", "camera"),
            ("Info.inputs:frameSkipCount", 9),
        ],
    },
)
print("Camera bridge ready: /camera/points, /camera/color, /camera/camera_info")
