"""Plan and move the arm: look at the truck, go around it, stop facing the port.

    listens:   /truck_box (find_truck_node), /port_pose (find_port_node), /joint_states
    publishes: /joint_command
    asks:      MoveIt, for joint angles (IK) and for a path that avoids the truck
"""
from math import radians

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    PlanningScene,
)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPositionIK, GetStateValidity
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker

ARM_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
GROUP = "ur_manipulator"
BASE = "base_link"
TIP = "tool0"
SUCCESS = 1

# Arm poses in degrees
LOOK = [-74, -59, 55, -176, 74, 0]  # the camera faces the truck
START = [0, -70, 90, -110, -90, 0]  # one side of the truck
GOAL = [170, -70, 90, -110, -90, 0]  # other side: a straight swing would hit the truck

MARGIN = 0.05  # extra space around the truck, in metres
PLAN_TRIES = 10
# Metres from the port to the flange, closest first. The gripper is about 0.16 long and must
# stay outside the box around the truck, so a turned truck (bigger box) needs more room.
STANDOFFS = [0.35, 0.40, 0.45, 0.10]



class PortDemoNode(Node):
    def __init__(self):
        super().__init__("port_demo_node")
        self.angles = None  # measured, radians, ARM_JOINTS order
        self.latest = {}  # newest message on each topic
        self.log_ = self.get_logger()
        self.create_subscription(JointState, "/joint_states", self.on_state, 10)
        self.create_subscription(Marker, "/truck_box", self.on_truck, 10)
        self.create_subscription(PoseStamped, "/port_pose", self.on_port, 10)
        self.joint_pub = self.create_publisher(JointState, "/joint_command", 10)
        self.scene_client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.valid_client = self.create_client(GetStateValidity, "/check_state_validity")
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")

    def on_state(self, msg):
        angles = dict(zip(msg.name, msg.position))
        self.angles = [angles[j] for j in ARM_JOINTS]

    def on_truck(self, msg):
        self.latest["/truck_box"] = msg

    def on_port(self, msg):
        self.latest["/port_pose"] = msg

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait_for(self, topic):
        """Wait for a message about a picture taken after now, when the arm is standing still."""
        start = self.now()
        while self.now() < start + 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            msg = self.latest.get(topic)
            if msg and Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 > start:
                return msg
        raise RuntimeError(f"Nothing on {topic}. Is its node running, and is it in view?")

    def ask(self, client, request):
        """Call a service and wait. Only call from main(), never from a callback."""
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"{client.srv_name} not found. Is move_group running?")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
        if future.result() is None:
            raise RuntimeError(f"No answer from {client.srv_name}")
        return future.result()

    # ---------------------------------------------------------------- tell MoveIt what is there
    def box(self, name, frame, low, high):
        low, high = np.array(low, float), np.array(high, float)
        box = CollisionObject(id=name, operation=CollisionObject.ADD)
        box.header.frame_id = frame
        box.primitives = [
            SolidPrimitive(type=SolidPrimitive.BOX, dimensions=(high - low).tolist())
        ]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = ((low + high) / 2).tolist()
        box.primitive_poses = [pose]
        return box

    def add_to_moveit(self, boxes=(), attached=()):
        """Tell MoveIt about boxes in the room, and boxes carried by the flange."""
        request = ApplyPlanningScene.Request()
        request.scene = PlanningScene(is_diff=True)
        request.scene.world.collision_objects = list(boxes)
        request.scene.robot_state.is_diff = True
        request.scene.robot_state.attached_collision_objects = [
            AttachedCollisionObject(link_name=TIP, object=b, touch_links=[TIP, "wrist_3_link"])
            for b in attached
        ]
        if not self.ask(self.scene_client, request).success:
            raise RuntimeError("MoveIt did not accept the boxes")

    def add_fixed_boxes(self):
        """The floor, gripper and camera: things MoveIt's robot model does not include."""
        self.add_to_moveit(
            boxes=[self.box("floor", BASE, [-2, -2, -0.12], [2, 2, -0.02])],
            attached=[
                self.box("gripper", TIP, [-0.08, -0.08, 0.0], [0.08, 0.08, 0.17]),
                self.box("camera", TIP, [-0.065, 0.035, 0.015], [0.065, 0.07, 0.05]),
            ],
        )

    def add_truck(self, marker):
        """Give the truck's box to MoveIt, a little bigger to be safe."""
        p, s = marker.pose.position, marker.scale
        centre, half = np.array([p.x, p.y, p.z]), np.array([s.x, s.y, s.z]) / 2 + MARGIN
        frame = marker.header.frame_id
        self.add_to_moveit(boxes=[self.box("truck", frame, centre - half, centre + half)])

    def check_start(self):
        """MoveIt cannot plan if the arm already touches something, so say what it touches."""
        request = GetStateValidity.Request()
        request.group_name = GROUP
        request.robot_state.is_diff = True
        request.robot_state.joint_state = JointState(name=ARM_JOINTS, position=self.angles)
        answer = self.ask(self.valid_client, request)
        if not answer.valid:
            touching = {f"{c.contact_body_1} and {c.contact_body_2}" for c in answer.contacts}
            raise RuntimeError(f"Raise the arm with the sliders first, touching: {touching}")

    # ---------------------------------------------------------------- plan
    def solve_ik(self, position, rotation, seed_degrees):
        """Flange pose -> joint angles in degrees, or None."""
        pose = PoseStamped()
        pose.header.frame_id = BASE
        p, q = pose.pose.position, pose.pose.orientation
        p.x, p.y, p.z = position.tolist()
        q.x, q.y, q.z, q.w = Rotation.from_matrix(rotation).as_quat().tolist()

        request = GetPositionIK.Request()
        r = request.ik_request
        r.group_name = GROUP
        r.ik_link_name = TIP
        r.pose_stamped = pose
        r.avoid_collisions = True
        r.timeout.sec = 1
        r.robot_state.is_diff = True  # keep the gripper and camera boxes
        r.robot_state.joint_state = JointState(
            name=ARM_JOINTS, position=np.radians(seed_degrees).tolist()
        )
        answer = self.ask(self.ik_client, request)
        if answer.error_code.val != SUCCESS:
            return None
        angles = dict(zip(answer.solution.joint_state.name, answer.solution.joint_state.position))
        angles = np.degrees([angles[j] for j in ARM_JOINTS])
        return (angles + 180) % 360 - 180  # the same pose with every joint within half a turn

    def face_port(self, port):
        """Joint angles that put the flange in front of the port, pointing at it."""
        p, q = port.pose.position, port.pose.orientation
        centre = np.array([p.x, p.y, p.z])
        axes = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()  # z points into the port
        now = np.degrees(self.angles)
        half_turn = np.diag([-1.0, -1.0, 1.0])
        for standoff in STANDOFFS:
            position = centre - standoff * axes[:, 2]
            answers = []
            # The gripper may be either way up, and each pose has several solutions
            for rotation in (axes, axes @ half_turn):
                for seed in (now, LOOK):
                    angles = self.solve_ik(position, rotation, seed)
                    if angles is not None:
                        answers.append(angles)
            if answers:
                self.log_.info(f"Stopping {standoff:.2f} m from the port")
                return min(answers, key=lambda angles: np.abs(angles - now).max())  # nearest
        raise RuntimeError("The arm cannot reach a pose in front of the port")

    def plan(self, goal_degrees):
        request = GetMotionPlan.Request()
        r = request.motion_plan_request
        r.group_name = GROUP
        r.allowed_planning_time = 5.0
        r.num_planning_attempts = 5
        r.max_velocity_scaling_factor = 0.2
        r.max_acceleration_scaling_factor = 0.2
        r.start_state.is_diff = True  # start from where the arm is now
        r.goal_constraints = [
            Constraints(
                joint_constraints=[
                    JointConstraint(
                        joint_name=name,
                        position=radians(angle),
                        tolerance_above=0.001,
                        tolerance_below=0.001,
                        weight=1.0,
                    )
                    for name, angle in zip(ARM_JOINTS, goal_degrees)
                ]
            )
        ]
        # The planner is random and MoveIt rejects paths that clip a box, so try a few times
        for _ in range(PLAN_TRIES):
            answer = self.ask(self.plan_client, request).motion_plan_response
            if answer.error_code.val == SUCCESS:
                return answer.trajectory.joint_trajectory
        raise RuntimeError(f"No path found, code: {answer.error_code.val}")

    # ---------------------------------------------------------------- move
    def follow(self, trajectory):
        """Send the planned angles at the planned times, then check that the arm arrived."""
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in trajectory.points]
        path = np.array([p.positions for p in trajectory.points])
        order = [trajectory.joint_names.index(j) for j in ARM_JOINTS]
        path = path[:, order]

        start = self.now()
        while self.now() - start < times[-1] + 1.0:  # 1 s extra to settle
            t = self.now() - start
            angles = [float(np.interp(t, times, path[:, i])) for i in range(6)]
            self.joint_pub.publish(JointState(name=ARM_JOINTS, position=angles))
            rclpy.spin_once(self, timeout_sec=0.02)

        error = np.degrees(np.abs(np.array(self.angles) - path[-1]).max())
        if error > 0.5:
            raise RuntimeError(f"The arm stopped {error:.1f} degrees from the goal")

    def go(self, name, goal_degrees):
        trajectory = self.plan(goal_degrees)
        self.log_.info(f"Moving to {name}: {len(trajectory.points)} waypoints")
        self.follow(trajectory)


def main(args=None):
    rclpy.init(args=args)
    node = PortDemoNode()
    try:
        while rclpy.ok() and node.angles is None:
            rclpy.spin_once(node)

        node.add_fixed_boxes()
        node.check_start()
        node.go("LOOK", LOOK)
        node.add_truck(node.wait_for("/truck_box"))
        port = node.wait_for("/port_pose")

        node.go("START", START)
        node.go("GOAL", GOAL)  # around the truck
        node.go("the port", node.face_port(port))

        port = node.wait_for("/port_pose")  # closer now, so more accurate
        node.go("the port, corrected", node.face_port(port))
        node.log_.info("Done: facing the port")
    except RuntimeError as e:
        node.log_.error(str(e))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()


if __name__ == "__main__":
    main()
