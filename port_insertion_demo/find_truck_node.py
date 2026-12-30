"""Find the truck or car with the depth camera.

    listens:   /camera/points
    publishes: /truck_box   (Marker: a box in the robot base frame, RViz can show it)
"""
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from port_insertion_demo.camera_tf import BASE, newest_with_tf, to_base

MIN_RANGE = 0.28  # closer points are the gripper (also a real D435's shortest range)
# Only look for the truck in this space, in metres from the robot base: x, y, z
REGION_MIN = np.array([-1.5, 0.25, 0.05])  # beyond the arm, above the floor
REGION_MAX = np.array([1.5, 1.6, 1.7])
HIDDEN_DEPTH = 0.6  # the camera cannot see behind the truck's front, so assume it is solid
MIN_POINTS = 200


class FindTruckNode(Node):
    def __init__(self):
        super().__init__("find_truck_node")
        self.clouds = deque(maxlen=3)  # the last few messages
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PointCloud2, "/camera/points", self.on_cloud, 1)
        self.box_pub = self.create_publisher(Marker, "/truck_box", 10)
        self.create_timer(0.3, self.find_truck)

    def on_cloud(self, msg):
        self.clouds.append(msg)

    def find_truck(self):
        cloud = newest_with_tf(self.tf_buffer, self.clouds)
        if cloud is None:
            return
        self.clouds.clear()
        points = read_points_numpy(cloud, ["x", "y", "z"], skip_nans=True)
        points = points[np.isfinite(points).all(axis=1) & (points[:, 2] > MIN_RANGE)]
        points = to_base(self.tf_buffer, cloud.header, points)
        points = points[((points > REGION_MIN) & (points < REGION_MAX)).all(axis=1)]
        if len(points) < MIN_POINTS:
            return  # the truck is not in view
        low, high = points.min(axis=0), points.max(axis=0)
        low[2] = 0.0  # it stands on the floor
        high[1] = max(high[1], low[1] + HIDDEN_DEPTH)
        self.publish_box(low, high, cloud.header.stamp)

    def publish_box(self, low, high, stamp):
        box = Marker(type=Marker.CUBE, action=Marker.ADD, ns="truck")
        box.header.frame_id = BASE
        box.header.stamp = stamp  # when the camera saw it
        centre, size = ((low + high) / 2).tolist(), (high - low).tolist()
        box.pose.position.x, box.pose.position.y, box.pose.position.z = centre
        box.scale.x, box.scale.y, box.scale.z = size
        box.color.r, box.color.g, box.color.a = 1.0, 0.5, 0.4
        self.box_pub.publish(box)
        self.get_logger().info(
            f"Truck from {low.round(2)} to {high.round(2)}", throttle_duration_sec=5.0
        )


def main(args=None):
    rclpy.init(args=args)
    node = FindTruckNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()


if __name__ == "__main__":
    main()
