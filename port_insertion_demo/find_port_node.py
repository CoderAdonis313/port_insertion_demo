"""Publish the charging port's pose, measured by mpose_rt (MegaPose, a separate program).

    listens:   UDP 127.0.0.1:5005   JSON packets from mpose_rt's rt_live.py, port pose in the camera
    publishes: /port_pose           PoseStamped in the robot base frame
               origin: centre of the port's outer face; x right, y down, z into the port

    mpose_rt needs the camera images: run frame_sender_node, then rt_live.py with --frame-port 5006.
"""
import json
import socket
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener

from port_insertion_demo.camera_tf import BASE, to_base

UDP_PORT = 5005
CAMERA = "camera"  # our TF frame of the image: x right, y down, z forward, as MegaPose uses
MAX_WAIT = 1.0  # seconds to wait for TF before dropping a pose
# Only trust a pose when the whole port is in the image: limits on x/z and y/z in the camera
IN_VIEW = np.array([0.6, 0.4])


class FindPortNode(Node):
    def __init__(self):
        super().__init__("find_port_node")
        self.waiting = deque(maxlen=20)  # poses that TF is not ready for yet
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseStamped, "/port_pose", 10)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", UDP_PORT))
        self.sock.setblocking(False)
        self.create_timer(0.02, self.read_packets)
        self.get_logger().info(f"Listening for mpose_rt on UDP port {UDP_PORT}")

    def read_packets(self):
        while True:
            try:
                packet = json.loads(self.sock.recv(65535))
            except BlockingIOError:
                break
            except ValueError:
                continue  # not JSON
            if not packet.get("valid"):
                self.get_logger().info(
                    f"mpose_rt: {packet.get('status')}", throttle_duration_sec=5.0
                )
            elif packet.get("timestamp_source") != "frame_sender":
                self.get_logger().warn(
                    "Pose ignored: run rt_live.py with --frame-port, so image times are sim times",
                    throttle_duration_sec=5.0,
                )
            else:
                self.waiting.append(packet)
        self.publish_ready()

    def publish_ready(self):
        """Publish the waiting poses that TF knows the camera's position for."""
        now = self.get_clock().now().nanoseconds
        for packet in list(self.waiting):
            stamp = Time(nanoseconds=packet["image_time_ns"]).to_msg()
            if self.tf_buffer.can_transform(BASE, CAMERA, Time.from_msg(stamp)):
                self.waiting.remove(packet)
                self.publish_pose(np.array(packet["T_camera_object"]), stamp)
            elif now - packet["image_time_ns"] > MAX_WAIT * 1e9:
                self.waiting.remove(packet)
                self.get_logger().warn("Pose dropped: no TF for it", throttle_duration_sec=5.0)

    def publish_pose(self, in_camera, stamp):
        centre, turn = in_camera[:3, 3], in_camera[:3, :3]
        if (np.abs(centre[:2]) > IN_VIEW * centre[2]).any():
            return  # the port is at the edge of the image

        # Move the centre and the tips of the port's x, y, z axes to the base frame
        header = Header(frame_id=CAMERA, stamp=stamp)
        tips = to_base(self.tf_buffer, header, np.vstack([centre, centre + turn.T]))
        centre, axes = tips[0], (tips[1:] - tips[0]).T

        msg = PoseStamped()
        msg.header.frame_id = BASE
        msg.header.stamp = stamp  # when the camera saw it
        p, q = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z = centre.tolist()
        q.x, q.y, q.z, q.w = Rotation.from_matrix(axes).as_quat().tolist()
        self.pose_pub.publish(msg)
        self.get_logger().info(f"Port at {centre.round(3)}", throttle_duration_sec=5.0)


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
