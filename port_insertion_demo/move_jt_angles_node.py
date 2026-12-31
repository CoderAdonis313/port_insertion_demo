import rclpy
from rclpy.node import Node, Timer
from std_msgs.msg import Int32
from sensor_msgs.msg import JointState
from math import radians, degrees

ARM_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


class MoveJTAnglesNode(Node):
    def __init__(self):
        super().__init__(node_name="move_arm_node")

        self.obs_freq = 10
        self.control_freq = 5
        self.finishFlag = False
        self.action_angles = [-75, -90, 90, -90, -90, 0]
        command_topic = "/joint_command"
        status_topic = "/joint_states"
        self.joint_state = None
        self.ANG_TOLERANCE = radians(10)

        self._timer = self.create_timer(
            timer_period_sec=1 / self.control_freq, callback=self.control_loop
        )

        self.joint_pub = self.create_publisher(
            msg_type=JointState,
            topic=command_topic,
            qos_profile=1,
        )

        self.joint_sub = self.create_subscription(
            msg_type=JointState, topic=status_topic, qos_profile=1, callback=self.on_state
        )
        self.log_ = self.get_logger()

    def on_state(self, msg: JointState):
        self.joint_state = msg
        self.log_.info("Received Joint state", throttle_duration_sec=5.0)

    def has_arrived(self):
        if self.joint_state is None:
            return False

        current_angles = list(self.joint_state.position)  # type: ignore
        target_angles = map(radians, self.action_angles)
        reached = True

        for c_ang, t_ang in zip(current_angles, target_angles):
            if self.ANG_TOLERANCE < abs(c_ang - t_ang):
                reached = False
                break

        return reached

    def control_loop(self):
        if self.has_arrived() == True:
            self.finishFlag = True
            self.log_.info("Arm has reached the target angle")
            return

        move_msg = JointState()
        move_msg.name = ARM_JOINTS
        move_msg.position = list(map(radians, self.action_angles))

        self.joint_pub.publish(move_msg)
        self.log_.info("Moved the joints", throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = MoveJTAnglesNode()

    try:
        while rclpy.ok() and node.finishFlag != True:
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        print("\nStopping Node")
    finally:
        node.destroy_node()


if __name__ == "__main__":
    main()
