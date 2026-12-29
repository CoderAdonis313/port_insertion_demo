"""Add a ROS 2 bridge to the scene that is open in Isaac Sim, so ROS nodes can read and move the arm.

Run it inside Isaac Sim, with your scene (for example scenes/port_demo.usd) open:
    Window > Script Editor, File > Open this file, Run.

This is an Isaac Sim script, not an rclpy node: it does not work with `python` or `ros2 run`.
Running it again replaces the old bridge with a new one.

Topics (only alive while the simulation is playing; this script presses Play):
    /joint_states   sensor_msgs/JointState   published by Isaac Sim: current angles in radians
    /joint_command  sensor_msgs/JointState   Isaac Sim listens: fill name + position (radians)
    /clock          rosgraph_msgs/Clock      simulation time

The bridge is added to the open scene only. The .usd file does not change unless you save it.
"""
import asyncio
import sys

if "omni.kit.app" not in sys.modules:
    sys.exit("Run this inside Isaac Sim: Window > Script Editor, open this file, Run.")

import omni.graph.core as og
import omni.kit.app
import omni.timeline
import omni.usd
import usdrt.Sdf
from pxr import PhysxSchema, Usd, UsdPhysics

ROBOT_PATH = "/World/ur5e"
# The bridge needs the prim that carries the articulation root, not the robot folder.
ARTICULATION_ROOT = ROBOT_PATH + "/root_joint"
GRAPH_PATH = "/World/RosBridge"
JOINT_STATES_TOPIC = "joint_states"
JOINT_COMMAND_TOPIC = "joint_command"


def turn_off_robot_gravity(stage):
    """A real UR arm holds up its own weight; without this the simulated wrist lags in some poses."""
    for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_PATH)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)


def add_ros_bridge(robot_path):
    """Wire the robot to ROS 2: publish its joint angles, obey joint commands."""
    og.Controller.edit(
        {"graph_path": GRAPH_PATH, "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("Tick", "omni.graph.action.OnPlaybackTick"),
                ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("ReadJoints", "isaacsim.sensors.physics.IsaacReadJointState"),
                ("PublishJoints", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                ("SubscribeJoints", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                ("Controller", "isaacsim.core.nodes.IsaacArticulationController"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            og.Controller.Keys.CONNECT: [
                # Every simulation step: read joints -> publish them
                ("Tick.outputs:tick", "ReadJoints.inputs:execIn"),
                ("ReadJoints.outputs:execOut", "PublishJoints.inputs:execIn"),
                ("ReadJoints.outputs:jointNames", "PublishJoints.inputs:jointNames"),
                ("ReadJoints.outputs:jointPositions", "PublishJoints.inputs:jointPositions"),
                ("ReadJoints.outputs:jointVelocities", "PublishJoints.inputs:jointVelocities"),
                ("ReadJoints.outputs:jointEfforts", "PublishJoints.inputs:jointEfforts"),
                ("ReadJoints.outputs:jointDofTypes", "PublishJoints.inputs:jointDofTypes"),
                ("ReadJoints.outputs:stageMetersPerUnit", "PublishJoints.inputs:stageMetersPerUnit"),
                ("ReadJoints.outputs:sensorTime", "PublishJoints.inputs:sensorTime"),
                # Every simulation step: take the latest command -> drive the joints
                ("Tick.outputs:tick", "SubscribeJoints.inputs:execIn"),
                ("Tick.outputs:tick", "Controller.inputs:execIn"),
                ("SubscribeJoints.outputs:jointNames", "Controller.inputs:jointNames"),
                ("SubscribeJoints.outputs:positionCommand", "Controller.inputs:positionCommand"),
                ("SubscribeJoints.outputs:velocityCommand", "Controller.inputs:velocityCommand"),
                ("SubscribeJoints.outputs:effortCommand", "Controller.inputs:effortCommand"),
                # Simulation clock
                ("Tick.outputs:tick", "PublishClock.inputs:execIn"),
                ("SimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                ("Context.outputs:context", "PublishJoints.inputs:context"),
                ("Context.outputs:context", "SubscribeJoints.inputs:context"),
                ("Context.outputs:context", "PublishClock.inputs:context"),
            ],
            og.Controller.Keys.SET_VALUES: [
                ("Controller.inputs:robotPath", robot_path),
                ("ReadJoints.inputs:prim", [usdrt.Sdf.Path(robot_path)]),
                ("PublishJoints.inputs:topicName", JOINT_STATES_TOPIC),
                ("SubscribeJoints.inputs:topicName", JOINT_COMMAND_TOPIC),
            ],
        },
    )


async def start_bridge():
    """Stop the simulation, add the bridge, and press Play."""
    app = omni.kit.app.get_app()
    stage = omni.usd.get_context().get_stage()
    if stage is None or not stage.GetPrimAtPath(ARTICULATION_ROOT):
        print(f"No robot at {ARTICULATION_ROOT}. Open your scene first, then run this again.")
        return

    app.get_extension_manager().set_extension_enabled_immediate("isaacsim.ros2.bridge", True)
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    await app.next_update_async()

    # turn_off_robot_gravity(stage)
    if stage.GetPrimAtPath(GRAPH_PATH):
        stage.RemovePrim(GRAPH_PATH)
        await app.next_update_async()
    add_ros_bridge(ARTICULATION_ROOT)
    await app.next_update_async()

    timeline.play()
    print("ROS bridge ready: /joint_states, /joint_command, /clock")


asyncio.ensure_future(start_bridge())
