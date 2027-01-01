"""Find the charging port with the colour and depth camera.

    listens:   /camera/color, /camera/camera_info, /camera/points
    publishes: /port_pose   (PoseStamped in the robot base frame: x right, y down, z into the port)

    colour image  -> match our picture of the port -> solvePnP -> where it is, which way is up
    depth points  -> fit a plane to the port                   -> which way it faces
"""
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from tf2_ros import Buffer, TransformListener

from port_insertion_demo.camera_tf import BASE, newest_with_tf, to_base

PICTURE = Path(__file__).resolve().parent.parent / "scenes/textures/ev_charging_port.png"
PORT_WIDTH, PORT_HEIGHT = 0.126, 0.117  # metres, size of the picture on the car
ENLARGE = 1.5  # more finds smaller ports, but is slower
MIN_MATCHES = 15  # fewer than this is not trusted
MIN_DEPTH_POINTS = 50


class FindPortNode(Node):
    def __init__(self):
        super().__init__("find_port_node")
        self.images = deque(maxlen=3)  # the last few messages
        self.clouds = deque(maxlen=3)
        self.lens = None  # 3x3 camera matrix: focal length and image centre
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Image, "/camera/color", self.on_image, 1)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, 1)
        self.create_subscription(PointCloud2, "/camera/points", self.on_cloud, 1)
        self.pose_pub = self.create_publisher(PoseStamped, "/port_pose", 10)

        self.sift = cv2.SIFT_create()
        picture = cv2.imread(str(PICTURE), cv2.IMREAD_GRAYSCALE)
        if picture is None:
            raise RuntimeError(f"Could not read {PICTURE}")
        self.picture_size = np.array([picture.shape[1], picture.shape[0]])
        self.picture_points, self.picture_features = self.sift.detectAndCompute(picture, None)
        self.create_timer(0.3, self.find_port)

    def on_image(self, msg):
        self.images.append(msg)

    def on_info(self, msg):
        self.lens = np.array(msg.k).reshape(3, 3)

    def on_cloud(self, msg):
        self.clouds.append(msg)

    def find_port(self):
        image = newest_with_tf(self.tf_buffer, self.images)
        cloud = newest_with_tf(self.tf_buffer, self.clouds)
        if image is None or cloud is None or self.lens is None:
            return
        self.images.clear()

        pixels = np.frombuffer(image.data, np.uint8).reshape(image.height, image.width, 3)
        found = self.match_picture(cv2.cvtColor(pixels, cv2.COLOR_RGB2GRAY))
        if found is None:
            return  # the port is not in view
        on_port, in_image = found
        ok, turn, centre = cv2.solvePnP(
            on_port, in_image, self.lens, None, flags=cv2.SOLVEPNP_IPPE
        )
        if not ok:
            return
        turn, centre = cv2.solvePnPRefineLM(on_port, in_image, self.lens, None, turn, centre)
        right, centre = cv2.Rodrigues(turn)[0][:, 0], centre.ravel()

        centre, tip, camera = to_base(
            self.tf_buffer, image.header, np.array([centre, centre + right, [0, 0, 0]])
        )
        points = read_points_numpy(cloud, ["x", "y", "z"], skip_nans=True)
        points = to_base(self.tf_buffer, cloud.header, points)

        # From far away a flat picture looks nearly the same at two tilts, so take z from depth
        z = self.facing(points, centre, camera)
        if z is None:
            return
        y = np.cross(z, tip - centre)
        y /= np.linalg.norm(y)
        x = np.cross(y, z)
        self.publish_pose(centre, np.column_stack([x, y, z]), image.header.stamp, len(on_port))

    def match_picture(self, image):
        """Return matching points: on the port in metres (N x 3), and in the image (N x 2)."""
        # Enlarge it, because the port is small in the image from far away
        image = cv2.resize(image, None, fx=ENLARGE, fy=ENLARGE, interpolation=cv2.INTER_CUBIC)
        points, features = self.sift.detectAndCompute(image, None)
        if len(points) < MIN_MATCHES:
            return None
        pairs = cv2.BFMatcher().knnMatch(self.picture_features, features, k=2)
        # Keep a match only if it is clearly better than the second best
        good = [a for a, b in pairs if a.distance < 0.75 * b.distance]
        if len(good) < MIN_MATCHES:
            return None
        on_picture = np.float64([self.picture_points[m.queryIdx].pt for m in good])
        in_image = np.float64([points[m.trainIdx].pt for m in good]) / ENLARGE

        # The port is flat, so all correct matches agree on one homography
        _, agree = cv2.findHomography(on_picture, in_image, cv2.RANSAC, 2.0)
        if agree is None or agree.sum() < MIN_MATCHES:
            return None
        agree = agree.ravel().astype(bool)

        # Picture pixels -> metres from the port's centre: x right, y down
        flat = (on_picture / self.picture_size - 0.5) * [PORT_WIDTH, PORT_HEIGHT]
        on_port = np.column_stack([flat, np.zeros(len(flat))])
        return on_port[agree], in_image[agree]

    def facing(self, points, centre, camera):
        """Fit a plane to the depth points on the port. Return its direction, into the truck."""
        points = points[np.linalg.norm(points - centre, axis=1) < PORT_HEIGHT / 2]
        if len(points) < MIN_DEPTH_POINTS:
            return None
        # The direction in which flat points spread the least is the plane's normal
        normal = np.linalg.svd(points - points.mean(axis=0), full_matrices=False)[2][2]
        return normal if normal @ (centre - camera) > 0 else -normal

    def publish_pose(self, centre, axes, stamp, matches):
        msg = PoseStamped()
        msg.header.frame_id = BASE
        msg.header.stamp = stamp  # when the camera saw it
        p, q = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z = centre.tolist()
        q.x, q.y, q.z, q.w = Rotation.from_matrix(axes).as_quat().tolist()
        self.pose_pub.publish(msg)
        self.get_logger().info(
            f"Port at {centre.round(3)}, {matches} matches", throttle_duration_sec=5.0
        )


def main(args=None):
    rclpy.init(args=args)
    node = FindPortNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()


if __name__ == "__main__":
    main()
