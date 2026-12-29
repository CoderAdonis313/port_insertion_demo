import omni.ui as ui, omni.usd
from pxr import UsdPhysics

stage = omni.usd.get_context().get_stage()
joints = [p for p in stage.Traverse()
          if p.IsA(UsdPhysics.RevoluteJoint) and p.HasAPI(UsdPhysics.DriveAPI, "angular")]
print("Joints found:", [p.GetName() for p in joints])

joint_window = ui.Window("Joint sliders", width=420, height=300)
with joint_window.frame:
    with ui.VStack(spacing=6):
        for p in joints:
            drive = UsdPhysics.DriveAPI(p, "angular")
            attr = drive.GetTargetPositionAttr() or drive.CreateTargetPositionAttr()
            model = ui.SimpleFloatModel(attr.Get() or 0.0)
            model.add_value_changed_fn(lambda m, a=attr: a.Set(m.as_float))
            with ui.HStack(height=28):
                ui.Label(p.GetName(), width=170)
                ui.FloatSlider(model=model, min=-180, max=180)
