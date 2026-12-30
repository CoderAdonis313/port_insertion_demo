"""Send the colour image to a program that cannot use ROS (mpose_rt, Python 3.9).

    listens: /camera/color
    serves:  TCP 127.0.0.1:5006. The client sends one byte to ask for the newest image.
             Reply: a 20-byte header (image time in ns, width, height, byte count), then rgb8.
"""
import socket
import struct
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

PORT = 5006
HEADER = struct.Struct("<QIII")


class FrameSenderNode(Node):
    def __init__(self):
        super().__init__("frame_sender_node")
        self.image = None
        self.new_image = threading.Condition()
        self.create_subscription(Image, "/camera/color", self.on_image, 1)

        self.server = socket.create_server(("127.0.0.1", PORT))
        threading.Thread(target=self.serve, daemon=True).start()
        self.get_logger().info(f"Waiting for a client on port {PORT}")

    def on_image(self, msg):
        with self.new_image:
            self.image = msg
            self.new_image.notify_all()

    def serve(self):
        """One client at a time. Each request gets an image the client has not seen yet."""
        while True:
            client, _ = self.server.accept()
            self.get_logger().info("Client connected")
            sent = None
            try:
                while client.recv(1):
                    with self.new_image:
                        self.new_image.wait_for(lambda: self.image is not None and self.image is not sent)
                        sent = self.image
                    stamp = sent.header.stamp.sec * 10**9 + sent.header.stamp.nanosec
                    data = bytes(sent.data)
                    client.sendall(HEADER.pack(stamp, sent.width, sent.height, len(data)) + data)
            except OSError:
                pass
            client.close()
            self.get_logger().info("Client disconnected")


def main(args=None):
    rclpy.init(args=args)
    node = FrameSenderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()


if __name__ == "__main__":
    main()
