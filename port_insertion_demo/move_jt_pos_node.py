import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from math import radians, degrees
from moveit_msgs.srv import GetPositionIK
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation

ARM_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
GROUP = "ur_manipulator"  # MoveIt's name for the arm
BASE = "base_link"  # poses are measured from here
TIP = "tool0"  # the flange
SUCCESS = 1  # MoveIt's "it worked" code


class MoveJTPosNode(Node):
    def __init__(self):
        super().__init__(node_name="move_arm_node")

        self.obs_freq = 10
        self.control_freq = 50
        self.finish_flag = False
        self.started_moving_flag = False
        self.action_position = [0.233, 0.276, 0.687]
        self.action_angles = None
        command_topic = "/joint_command"
        status_topic = "/joint_states"
        self.joint_state = None
        self.DIST_TOLERANCE = 0.05
        self.ANG_TOLERANCE = radians(10)
        self.DEFAULT_EFFECTOR_ORIENTATION = [0, 0, 90]


        self._timer = self.create_timer(
            timer_period_sec=1 / self.control_freq, callback=self.control_loop
        )

        self.ik_client = self.create_client(
            srv_type=GetPositionIK,
            srv_name="/compute_ik",
        )

        self.joint_pub = self.create_publisher(
            msg_type=JointState,
            topic=command_topic,
            qos_profile=10,
        )

        self.joint_sub = self.create_subscription(
            msg_type=JointState, topic=status_topic, qos_profile=10, callback=self.on_state
        )
        self.log_ = self.get_logger()

    def process_request(self, client, request):
        """Send a request and wait. Only call from main(), never from a callback."""
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"{client.srv_name} not found. Is move_group running?")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if future.result() is None:
            raise RuntimeError(f"No answer from {client.srv_name}")
        return future.result()

    def on_state(self, msg: JointState):
        self.joint_state = msg
        self.log_.info("Received Joint state", throttle_duration_sec=5.0)

    def has_arrived(self):
        if self.joint_state is None:
            return False

        if self.action_angles is None:
            return False

        current_angles = list(self.joint_state.position)  # type: ignore
        target_angles = self.action_angles  # already in radians
        reached = True

        for c_ang, t_ang in zip(current_angles, target_angles):
            if self.ANG_TOLERANCE < abs(c_ang - t_ang):
                reached = False
                break
        return reached

    def compute_ik(self, pose: PoseStamped):
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP
        req.ik_request.ik_link_name = TIP
        req.ik_request.pose_stamped = pose
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = 1
        # Send only the arm joints: the gripper joints crash move_group
        current = dict(zip(self.joint_state.name, self.joint_state.position)) # type: ignore
        req.ik_request.robot_state.joint_state.name = ARM_JOINTS
        req.ik_request.robot_state.joint_state.position = [current[j] for j in ARM_JOINTS]

        try:
            res = self.process_request(self.ik_client, req)
            assert res is not None

            if res.error_code.val != SUCCESS:
                raise Exception(f"IK failed, code: {res.error_code.val}")
                return None

            joints = res.solution.joint_state
            angles = dict(zip(joints.name, joints.position))
            self.log_.info("Received joint angles to move")
            return [angles[j] for j in ARM_JOINTS]

        except Exception as e:
            self.log_.error(f"ERROR: {e}")

    def start_moving(self):
        """Get the target angles from IK. Only call from main(), never from a callback."""
        action_pose = PoseStamped()
        action_pose.header.frame_id = BASE
        action_pose.header.stamp = self.get_clock().now().to_msg()
        action_pose.pose.position.x = self.action_position[0]
        action_pose.pose.position.y = self.action_position[1]
        action_pose.pose.position.z = self.action_position[2]
        quats = Rotation.from_euler("xyz", self.DEFAULT_EFFECTOR_ORIENTATION, degrees=True).as_quat(canonical=True)
        action_pose.pose.orientation.x = quats[0]
        action_pose.pose.orientation.y = quats[1]
        action_pose.pose.orientation.z = quats[2]
        action_pose.pose.orientation.w = quats[3]


        self.action_angles = self.compute_ik(action_pose)
        if self.action_angles is not None:
            self.started_moving_flag = True

    def control_loop(self):
        if self.started_moving_flag == False:
            return

        if self.has_arrived() == True:
            self.finish_flag = True
            self.log_.info("Arm has reached the target angle")
            return

        move_msg = JointState()
        move_msg.name = ARM_JOINTS
        move_msg.header.stamp = self.get_clock().now().to_msg()
        move_msg.position = self.action_angles

        self.joint_pub.publish(move_msg)
        self.log_.info("Moved the joints", throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = MoveJTPosNode()

    try:
        while rclpy.ok() and node.finish_flag != True:
            rclpy.spin_once(node)
            if node.joint_state is not None and node.started_moving_flag == False:
                node.start_moving()

    except KeyboardInterrupt:
        print("\nStopping Node")
    finally:
        node.destroy_node()


if __name__ == "__main__":
    main()
