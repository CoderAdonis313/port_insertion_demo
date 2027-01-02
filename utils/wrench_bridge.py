"""Publish the force and torque at the wrist, like a force-torque sensor bolted between arm and gripper.

Run it inside Isaac Sim, with your scene open:
    Window > Script Editor, File > Open this file, Run. Then press Play.

Topic: /wrench  geometry_msgs/WrenchStamped  (newtons and newton-metres, in the wrist_3_link frame)
The wrist effort is already in /joint_states. Nothing is added to the scene file.
"""
import builtins

import omni.kit.app
import omni.physx

omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.ros2.bridge", True)

import rclpy
from geometry_msgs.msg import WrenchStamped
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationManager
from rclpy.time import Time

ROBOT = "/World/ur5e/root_joint"
LINK = "wrist_3_link"

if not rclpy.ok():
    rclpy.init()
node = rclpy.create_node("wrench_bridge")
publisher = node.create_publisher(WrenchStamped, "wrench", 10)
robot = Articulation(ROBOT)


def publish_wrench(dt):
    """Runs after every physics step while the simulation plays."""
    if not robot.is_physics_tensor_entity_valid():
        return
    link = robot.get_link_indices(LINK).numpy().flatten()
    force, torque = robot.get_link_incoming_joint_force(link_indices=link)
    msg = WrenchStamped()
    msg.header.stamp = Time(seconds=SimulationManager.get_simulation_time()).to_msg()
    msg.header.frame_id = LINK
    msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = force.numpy().flatten().tolist()
    msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = torque.numpy().flatten().tolist()
    publisher.publish(msg)


# Kept in builtins so it stays alive after the script ends; running again replaces the old one.
builtins.wrench_bridge = omni.physx.get_physx_interface().subscribe_physics_step_events(publish_wrench)
print("Publishing /wrench while the simulation plays")
