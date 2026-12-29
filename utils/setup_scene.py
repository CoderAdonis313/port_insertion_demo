"""Build the port-insertion demo scene: ground, lights, UR5e + Robotiq 2F-85, wrist RealSense.

Two ways to use it:
  1. From a terminal (opens Isaac Sim with the scene ready):
         conda activate env_isaacsim
         python ~/Dev/port-insertion-demo/sim/setup_scene.py
  2. Inside an open Isaac Sim: File > New, then Window > Script Editor,
     File > Open this file, and Run.

Add --check to the terminal command to run headless, move the arm for a few
seconds of simulated time, and print whether the gripper stayed on the flange.
"""
import sys

CHECK = "--check" in sys.argv

# Start Isaac Sim only if we are not already running inside it.
app = None
if "omni.kit.app" not in sys.modules:
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": CHECK})

import omni.timeline
import omni.usd
from omni.physx.scripts import physicsUtils
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics

# ---------------------------------------------------------------- settings
ROBOT_PATH = "/World/ur5e"
CAMERA_SIDE = 1  # 1 or -1: which flat side of the gripper ring the camera sits on
FALLBACK_ASSETS = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.3"

# Camera pose in the wrist_3_link frame (+Z points out of the flange).
# 0.052 m = 37.5 mm gripper ring radius + half of the 29 mm camera body.
# 0.033 m centres the 26 mm deep body on the 40 mm long ring.
CAMERA_OFFSET = Gf.Vec3d(0.0, CAMERA_SIDE * 0.052, 0.033)
CAMERA_ORIENT = Gf.Quatf(0.5, -0.5, -0.5, -0.5) if CAMERA_SIDE > 0 else Gf.Quatf(0.5, 0.5, -0.5, 0.5)

# Gripper pose in the wrist_3_link frame: same origin, turned 90 degrees about
# the tool axis. The asset's own joint frame is 180 degrees off from this.
GRIPPER_JOINT_ROT = Gf.Quatf(0.70710678, 0, 0, 0.70710678)


def assets_root():
    try:
        from isaacsim.storage.native import get_assets_root_path

        return get_assets_root_path() or FALLBACK_ASSETS
    except Exception:
        return FALLBACK_ASSETS


def build_scene(stage):
    root = assets_root()

    # World, units and gravity
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    if not any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse()):
        scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr(9.81)

    # 1. Ground: visible mesh plus a collision plane at z = 0
    physicsUtils.add_ground_plane(stage, "/World/GroundPlane", "Z", 5.0, Gf.Vec3f(0, 0, 0), Gf.Vec3f(0.5))

    # 2. Lights: one shining straight down, one dim surround so shadows are not black
    UsdLux.DistantLight.Define(stage, "/World/TopLight").CreateIntensityAttr(3000)
    UsdLux.DomeLight.Define(stage, "/World/FillLight").CreateIntensityAttr(300)

    # 3. Arm with the built-in Robotiq 2F-85 gripper
    robot = stage.DefinePrim(ROBOT_PATH, "Xform")
    robot.GetReferences().AddReference(root + "/Isaac/Robots/UniversalRobots/ur5e/ur5e.usd")
    robot.GetVariantSet("Gripper").SetVariantSelection("Robotiq_2f_85")

    # Make the wrist-to-gripper joint agree with where the gripper is drawn,
    # so it stays flat on the flange when the simulation plays.
    joint = UsdPhysics.Joint(stage.GetPrimAtPath(ROBOT_PATH + "/joints/robot_gripper_joint"))
    joint.GetLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0))
    joint.GetLocalRot0Attr().Set(GRIPPER_JOINT_ROT)
    joint.GetLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    joint.GetLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))

    # 4. RealSense D455 on the gripper ring, moving with wrist_3_link
    cam_path = Sdf.Path(ROBOT_PATH + "/wrist_3_link/rsd455")
    mount = UsdGeom.Xform.Define(stage, cam_path)
    mount.GetPrim().GetReferences().AddReference(root + "/Isaac/Sensors/RealSense/D455/rsd455.usd")
    mount.ClearXformOpOrder()
    mount.AddTranslateOp().Set(CAMERA_OFFSET)
    mount.AddOrientOp().Set(CAMERA_ORIENT)
    # The camera model is its own rigid body; switch that off so it rides on the wrist.
    body = stage.OverridePrim(cam_path.AppendChild("RSD455"))
    body.CreateAttribute("physics:rigidBodyEnabled", Sdf.ValueTypeNames.Bool).Set(False)


def check(stage):
    """Play physics, swing the arm, and measure how far the gripper is from the flange."""
    import omni.physx

    for name, deg in (("shoulder_lift_joint", -60.0), ("elbow_joint", 70.0), ("wrist_3_joint", 90.0)):
        drive = UsdPhysics.DriveAPI.Get(stage.GetPrimAtPath(f"{ROBOT_PATH}/joints/{name}"), "angular")
        drive.GetTargetPositionAttr().Set(deg)

    omni.timeline.get_timeline_interface().play()
    for _ in range(300):
        app.update()

    physx = omni.physx.get_physx_interface()

    def world(path):
        t = physx.get_rigidbody_transformation(path)
        if not t["ret_val"]:
            raise RuntimeError(f"physics has no rigid body at {path}")
        x, y, z, w = t["rotation"]
        return Gf.Matrix4d().SetRotate(Gf.Quatd(w, Gf.Vec3d(x, y, z))).SetTranslateOnly(Gf.Vec3d(*t["position"]))

    wrist = world(ROBOT_PATH + "/wrist_3_link")
    base = world(ROBOT_PATH + "/Gripper/Robotiq_2F_85/base_link")
    want = Gf.Matrix4d().SetRotate(Gf.Quatd(GRIPPER_JOINT_ROT.GetReal(), Gf.Vec3d(*GRIPPER_JOINT_ROT.GetImaginary()))) * wrist
    err = base * want.GetInverse()
    print("CHECK wrist_3_link position after move:", [round(v, 3) for v in wrist.ExtractTranslation()])
    print(
        "CHECK gripper offset from flange: %.2f mm, %.2f deg"
        % (1000 * err.ExtractTranslation().GetLength(), err.ExtractRotation().GetAngle())
    )
    omni.timeline.get_timeline_interface().stop()


# Build the scene when run directly or from the Script Editor, but not when
# another script imports build_scene from this file.
if __name__ != "setup_scene":
    if app is not None:
        omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()

    if stage.GetPrimAtPath(ROBOT_PATH):
        print("This scene already has a robot at", ROBOT_PATH, "- use File > New first, then run again.")
    else:
        omni.timeline.get_timeline_interface().stop()
        build_scene(stage)
        print("Scene ready: ground, lights, UR5e with gripper, wrist camera.")

    if app is not None:
        for _ in range(10):
            app.update()
        if CHECK:
            check(stage)
        else:
            while app.is_running():
                app.update()
        app.close()
