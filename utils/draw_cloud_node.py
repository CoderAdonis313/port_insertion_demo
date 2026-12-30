"""Draw the point cloud from /camera/points in a window.

Drag to rotate, + and - to zoom, r to reset, q to quit. Red is near, blue is far.
"""
from math import cos, radians, sin

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy

WINDOW = "Point cloud"
WIDTH, HEIGHT = 960, 640
MAX_RANGE = 2.0  # metres, farther points are not drawn
PIVOT = np.array([0.0, 0.0, 0.8])  # the view turns around this point in front of the camera


class DrawCloudNode(Node):
    def __init__(self):
        super().__init__("draw_cloud_node")
        self.points = np.empty((0, 3))  # x right, y down, z forward, in metres
        self.mouse = None
        self.reset_view()
        self.create_subscription(PointCloud2, "/camera/points", self.on_cloud, 1)

    def reset_view(self):
        self.yaw, self.pitch, self.zoom = 30.0, -20.0, 500.0

    def on_cloud(self, msg):
        points = read_points_numpy(msg, ["x", "y", "z"], skip_nans=True)
        self.points = points[(points[:, 2] > 0.01) & (points[:, 2] < MAX_RANGE)]

    def on_mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.mouse = (x, y)
        elif event == cv2.EVENT_LBUTTONUP:
            self.mouse = None
        elif event == cv2.EVENT_MOUSEMOVE and self.mouse:
            self.yaw += 0.4 * (x - self.mouse[0])
            self.pitch += 0.4 * (y - self.mouse[1])
            self.mouse = (x, y)

    def draw(self):
        image = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
        if len(self.points) == 0:
            cv2.putText(image, "Waiting for /camera/points", (20, 40), 0, 0.8, (255, 255, 255))
            return image

        # Turn the cloud around the pivot
        a, b = radians(self.yaw), radians(self.pitch)
        turn_yaw = np.array([[cos(a), 0, sin(a)], [0, 1, 0], [-sin(a), 0, cos(a)]])
        turn_pitch = np.array([[1, 0, 0], [0, cos(b), -sin(b)], [0, sin(b), cos(b)]])
        p = (self.points - PIVOT) @ (turn_pitch @ turn_yaw).T + [0, 0, 1.5]

        # 3D point -> pixel
        z = np.maximum(p[:, 2], 0.01)
        u = (WIDTH / 2 + self.zoom * p[:, 0] / z).astype(int)
        v = (HEIGHT / 2 + self.zoom * p[:, 1] / z).astype(int)

        # Colour by distance from the camera
        near = 255 * (1 - self.points[:, 2] / MAX_RANGE)
        colors = cv2.applyColorMap(near.astype(np.uint8), cv2.COLORMAP_JET)[:, 0]

        # Far dots first, so near dots cover them
        ok = (p[:, 2] > 0.05) & (u >= 0) & (u < WIDTH - 1) & (v >= 0) & (v < HEIGHT - 1)
        order = np.argsort(-z[ok])
        u, v, colors = u[ok][order], v[ok][order], colors[ok][order]
        for du, dv in ((0, 0), (1, 0), (0, 1), (1, 1)):  # each dot is 2 x 2 pixels
            image[v + dv, u + du] = colors

        distance = self.points[:, 2]
        text = f"{len(distance)} points, {distance.min():.2f} to {distance.max():.2f} m"
        cv2.putText(image, text, (20, 40), 0, 0.7, (255, 255, 255))
        return image


def main(args=None):
    rclpy.init(args=args)
    node = DrawCloudNode()
    cv2.namedWindow(WINDOW)
    cv2.setMouseCallback(WINDOW, node.on_mouse)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            cv2.imshow(WINDOW, node.draw())
            key = cv2.waitKey(1) & 0xFF
            if key == ord("+") or key == ord("="):
                node.zoom *= 1.1
            elif key == ord("-"):
                node.zoom /= 1.1
            elif key == ord("r"):
                node.reset_view()
            elif key == ord("q") or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()


if __name__ == "__main__":
    main()
