"""Add damping to the arm's joints so they follow a moving target without stalling.

Run it in the open Isaac Sim: Window > Script Editor, open this file, Run.
Save the scene afterwards to keep it.
"""
import omni.usd
from pxr import UsdPhysics

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"]

stage = omni.usd.get_context().get_stage()
for name in JOINTS:
    joint = stage.GetPrimAtPath(f"/World/ur5e/joints/{name}_joint")
    drive = UsdPhysics.DriveAPI(joint, "angular")
    drive.CreateDampingAttr(0.05 * drive.GetStiffnessAttr().Get())
print("Arm joints damped.")
