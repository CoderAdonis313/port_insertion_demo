"""Show the wrist camera's point cloud live in its own Isaac Sim window.

In Isaac Sim: Window > Script Editor, File > Open this file, Run, then press Play.
Run it again, or close the window, to turn it off. Nothing is added to the scene file.

In the window: drag to rotate, scroll to zoom.
"""
import builtins

import numpy as np
import omni.kit.app
import omni.replicator.core as rep
import omni.timeline
import omni.ui as ui
import omni.usd
from pxr import UsdGeom

CAMERA = "/World/ur5e/wrist_3_link/rsd455/RSD455/Camera_Pseudo_Depth"
WIDTH, HEIGHT = 1280, 720
PIXEL_STEP = 4  # use every 4th pixel; smaller = denser but slower
MAX_RANGE = 2.0  # ignore anything farther than this (metres)
UPDATE_EVERY = 10  # read a new cloud once per this many frames

WINDOW = "Point Cloud"
VIEW_W, VIEW_H = 960, 640  # size of the picture drawn in the window
START_YAW, START_PITCH = 35.0, 20.0  # starting view angle in degrees; 0, 0 looks along the camera


def depth_to_points(depth, fx, fy, cx, cy):
    """Deprojection: depth image -> 3D points in the camera frame (x right, y down, z forward).

    Also returns the pixel (v, u) each point came from.
    """
    v, u = np.mgrid[0 : depth.shape[0] : PIXEL_STEP, 0 : depth.shape[1] : PIXEL_STEP]
    z = depth[v, u].astype(float)
    keep = np.isfinite(z) & (z > 0) & (z < MAX_RANGE)
    u, v, z = u[keep], v[keep], z[keep]
    x = (u - cx) * z / fx
    y = (v - cy) * z / fy
    return np.stack([x, y, z], axis=1), v, u


def distance_colors(z):
    """Red = near, blue = far, scaled to the distances actually in view."""
    near, far = np.percentile(z, [2, 98])
    t = np.clip((z - near) / max(far - near, 1e-6), 0, 1)
    rgb = np.stack([1.5 - np.abs(4 * t - c) for c in (1, 2, 3)], axis=1)
    return (255 * np.clip(rgb, 0, 1)).astype(np.uint8)


def draw_points(points, colors, yaw, pitch, zoom):
    """Draw 3D points as dots on a black picture, seen from the chosen angle."""
    image = np.zeros((VIEW_H, VIEW_W, 4), dtype=np.uint8)
    image[..., 3] = 255
    if len(points) == 0:
        return image
    centre = np.median(points, axis=0)
    cy, sy, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
    turn = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    p = (points - centre) @ turn.T
    p[:, 2] += centre[2] / zoom  # step back from the centre of the cloud
    front = p[:, 2] > 0.02
    p, c = p[front], colors[front]
    u = (VIEW_W / 2 + 0.5 * VIEW_W * p[:, 0] / p[:, 2]).astype(int)
    v = (VIEW_H / 2 + 0.5 * VIEW_W * p[:, 1] / p[:, 2]).astype(int)
    order = np.argsort(-p[:, 2])  # far dots first, so near dots cover them
    u, v, c = u[order], v[order], c[order]
    for dv in (0, 1):  # each dot is 2 x 2 pixels
        for du in (0, 1):
            ok = (u + du >= 0) & (u + du < VIEW_W) & (v + dv >= 0) & (v + dv < VIEW_H)
            image[v[ok] + dv, u[ok] + du, :3] = c[ok]
    return image


class PointCloudWindow:
    def __init__(self):
        self.stage = omni.usd.get_context().get_stage()
        self.product = rep.create.render_product(CAMERA, (WIDTH, HEIGHT))
        self.depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        self.rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self.depth.attach(self.product)
        self.rgb.attach(self.product)

        self.points = np.zeros((0, 3))  # newest cloud, in the camera frame
        self.camera_colors = np.zeros((0, 3), dtype=np.uint8)
        self.frame = 0
        self.redraw = True
        self.build_window()
        self.reset_view()
        stream = omni.kit.app.get_app().get_update_event_stream()
        self.sub = stream.create_subscription_to_pop(self.on_update, name="show_pointcloud")

    # ------------------------------------------------------------ window
    def build_window(self):
        self.provider = ui.ByteImageProvider()
        self.window = ui.Window(WINDOW, width=640, height=480)
        with self.window.frame:
            with ui.VStack(spacing=4):
                with ui.HStack(height=24, spacing=6):
                    ui.Button("Reset view", width=90, clicked_fn=self.reset_view)
                    self.use_camera_colors = ui.CheckBox(width=20).model
                    ui.Label("Camera colours", width=110)
                    self.status = ui.Label("Press Play to start")
                self.picture = ui.ImageWithProvider(
                    self.provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT
                )
        self.use_camera_colors.add_value_changed_fn(lambda _m: self.request_redraw())
        self.picture.set_mouse_pressed_fn(lambda x, y, *_: self.start_drag(x, y))
        self.picture.set_mouse_moved_fn(lambda x, y, *_: self.drag(x, y))
        self.picture.set_mouse_wheel_fn(lambda _x, y, *_: self.scroll(y))
        self.last_mouse = None

    def request_redraw(self):
        self.redraw = True

    def reset_view(self):
        self.yaw, self.pitch, self.zoom = np.radians(START_YAW), np.radians(START_PITCH), 1.0
        self.redraw = True

    def start_drag(self, x, y):
        self.last_mouse = (x, y)

    def drag(self, x, y):
        if self.last_mouse:
            self.yaw -= 0.01 * (x - self.last_mouse[0])
            self.pitch = float(np.clip(self.pitch + 0.01 * (y - self.last_mouse[1]), -1.5, 1.5))
            self.redraw = True
        self.last_mouse = (x, y)

    def scroll(self, amount):
        self.zoom = float(np.clip(self.zoom * 1.1 ** np.sign(amount), 0.2, 10))
        self.redraw = True

    # -------------------------------------------------------------- data
    def on_update(self, _event):
        if not self.window.visible:  # the user closed the window
            self.close()
            return
        self.frame += 1
        if self.frame == 3:  # a new window can only be docked once it has been drawn
            viewport = ui.Workspace.get_window("Viewport")
            if viewport:
                self.window.dock_in(viewport, ui.DockPosition.RIGHT, 0.5)
        if self.frame % UPDATE_EVERY == 0 and omni.timeline.get_timeline_interface().is_playing():
            self.read_camera()
        if self.redraw:
            self.redraw = False
            self.draw()

    def read_camera(self):
        depth, rgb = np.asarray(self.depth.get_data()), np.asarray(self.rgb.get_data())
        if depth.size == 0 or rgb.size == 0:
            return  # the camera has not produced a frame yet
        camera = UsdGeom.Camera(self.stage.GetPrimAtPath(CAMERA))
        fx = WIDTH * camera.GetFocalLengthAttr().Get() / camera.GetHorizontalApertureAttr().Get()
        self.points, v, u = depth_to_points(depth, fx, fx, WIDTH / 2, HEIGHT / 2)
        self.camera_colors = rgb[v, u, :3]
        z = self.points[:, 2]
        self.status.text = f"{len(z)} points, {z.min():.2f} to {z.max():.2f} m" if len(z) else "Nothing in range"
        self.redraw = True

    def draw(self):
        if len(self.points) == 0 or self.use_camera_colors.as_bool:
            colors = self.camera_colors
        else:
            colors = distance_colors(self.points[:, 2])
        self.image = draw_points(self.points, colors, self.yaw, self.pitch, self.zoom)
        self.provider.set_bytes_data(bytearray(self.image.tobytes()), [VIEW_W, VIEW_H])

    def close(self):
        self.sub = None
        self.depth.detach()
        self.rgb.detach()
        self.product.destroy()
        self.window.destroy()
        builtins.pointcloud_view = None


# Run once = on, run again = off.
if getattr(builtins, "pointcloud_view", None):
    builtins.pointcloud_view.close()
    print("Point cloud window closed.")
else:
    builtins.pointcloud_view = PointCloudWindow()
    print("Point cloud window open. Press Play to fill it.")
