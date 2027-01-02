import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
import numpy as np


class DetectContactNode(Node):
    def __init__(self):
        super().__init__(node_name="detect_contact_node")

        self.hits = 0
        self.rest = None
        self.contact = False

        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.detect_pub = self.create_publisher(
            msg_type=Bool, topic="/contact", qos_profile=latched_qos
        )

        self.create_subscription(
            msg_type=WrenchStamped,
            topic="/wrench",
            qos_profile=10,
            callback=self.on_wrench,
        )

        # Call this before each approach, with the arm still and lined up with the port
        self.create_service(
            srv_type=Trigger, srv_name="/reset_contact", callback=self.on_reset
        )

        self.create_timer(timer_period_sec=0.1, callback=self.control_loop)

    def on_reset(self, request, response):
        self.rest = None  # the next reading becomes the new resting force
        self.hits = 0
        self.contact = False
        response.success = True
        return response

    def on_wrench(self, msg):
        f = msg.wrench.force
        force = np.array([f.x, f.y, f.z])

        if self.rest is None:  # first reading, arm still, just before the approach
            self.rest = force
            return

        change = np.linalg.norm(force - self.rest)
        self.hits = self.hits + 1 if change > 10.0 else 0  # newtons

        if self.hits >= 5 and not self.contact:  # 5 readings in a row
            self.contact = True
            self.get_logger().info("Detected Contact")

    def control_loop(self):
        new_msg = Bool()
        new_msg.data = self.contact
        self.detect_pub.publish(new_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DetectContactNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nStopping the node")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
