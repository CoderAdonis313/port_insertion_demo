"""Plan and move the arm: look from far, find the port, lock its pose, move to it.

    1. go to VIEW, a safe pose far from the car
    2. turn the wrist slowly until find_port_node reports the port
    3. hold still: if the pose stays the same for 5 seconds, lock it (a snapshot)
    4. plan around the car to a pose in front of the port, then move straight in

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
VIEW = [119, -154, 38, -64, -90, 180]  # safe, far from the car, camera facing it
WRIST_2 = 4  # index of wrist_2_joint: turning it pans the camera

# Scan: turn wrist_2 to these angles from VIEW, in order, until the port is seen
SCAN_OFFSETS = [0, -15, -45]  # degrees
SCAN_SPEED = 10.0  # degrees a second
# Lock: the port's pose must stay the same this long while the arm holds still
SETTLE_SECONDS = 1.0
HOLD_SECONDS = 10.0
MIN_POSES = 5
MAX_SPREAD = 0.05  # metres: MegaPose jitters at this distance; the median is used
MAX_TILT = 15.0  # degrees
LOCK_TRIES = 6  # holds at one spot before turning on
SCAN_ROUNDS = 3  # full sweeps before giving up

# Approach, in metres
GRIPPER_LENGTH = 0.16  # flange to fingertips
GAP = 0.10  # fingertips stop this far from the port's face
STRAIGHTS = [0.15, 0.10, 0.05, 0.0]  # length of the straight last part: the longest the arm can reach
STRAIGHT_SPEED = 0.03  # metres a second
STEP = 0.01  # the straight line is solved every centimetre

MARGIN = 0.05  # extra space around the car, in metres
PLAN_TRIES = 10


class PortDemoNode(Node):
    def __init__(self):
        super().__init__("port_demo_node")
        self.angles = None  # measured, radians, ARM_JOINTS order
        self.latest = {}  # newest message on each topic
        self.wrist_command = 0.0  # last wrist_2 angle sent during the scan
        self.look_after = 0.0  # ignore port poses older than this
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

    def is_valid(self, angles):
        """Ask MoveIt whether the arm at these angles (radians) touches anything."""
        request = GetStateValidity.Request()
        request.group_name = GROUP
        request.robot_state.is_diff = True
        request.robot_state.joint_state = JointState(name=ARM_JOINTS, position=list(angles))
        answer = self.ask(self.valid_client, request)
        touching = {f"{c.contact_body_1} and {c.contact_body_2}" for c in answer.contacts}
        return answer.valid, touching

    def check_start(self):
        """MoveIt cannot plan if the arm already touches something, so say what it touches."""
        valid, touching = self.is_valid(self.angles)
        if not valid:
            raise RuntimeError(f"Raise the arm with the sliders first, touching: {touching}")

    # ---------------------------------------------------------------- find the port
    def new_port_pose(self, after):
        """The newest /port_pose if its picture was taken after this time, else None."""
        msg = self.latest.get("/port_pose")
        if msg and Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 > after:
            return msg
        return None

    def turn_until_seen(self, goal):
        """Turn slowly towards goal (radians). True when the port is seen, False at the goal."""
        command = np.array(self.angles)
        command[WRIST_2] = self.wrist_command
        last = self.now()
        while abs(goal[WRIST_2] - command[WRIST_2]) > 1e-4:
            rclpy.spin_once(self, timeout_sec=0.02)
            now = self.now()
            step = radians(SCAN_SPEED) * (now - last)
            last = now
            command[WRIST_2] += np.clip(goal[WRIST_2] - command[WRIST_2], -step, step)
            self.wrist_command = command[WRIST_2]
            self.joint_pub.publish(JointState(name=ARM_JOINTS, position=command.tolist()))
            if self.new_port_pose(after=self.look_after):
                return True
        # At the goal: wait a little, the port may be in view from here
        end = self.now() + 3.0
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.new_port_pose(after=self.look_after):
                return True
        return False

    def lock_port(self):
        """Hold still and collect poses. Return (centre, direction into the port) or None."""
        start = self.now() + SETTLE_SECONDS
        poses, last = [], None
        while self.now() < start + HOLD_SECONDS:
            rclpy.spin_once(self, timeout_sec=0.05)
            msg = self.new_port_pose(after=start)
            if msg is not None and msg is not last:
                last = msg
                p, q = msg.pose.position, msg.pose.orientation
                z = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()[:, 2]
                poses.append([p.x, p.y, p.z, *z])
        if len(poses) < MIN_POSES:
            self.log_.info(f"Not locked: only {len(poses)} poses in {HOLD_SECONDS:.0f} s")
            return None

        poses = np.array(poses)
        centre = np.median(poses[:, :3], axis=0)
        z = np.median(poses[:, 3:], axis=0)
        z /= np.linalg.norm(z)
        # 9 poses in 10 must agree: MegaPose gives an odd one now and then
        spread = np.percentile(np.linalg.norm(poses[:, :3] - centre, axis=1), 90)
        tilt = np.percentile(np.degrees(np.arccos(np.clip(poses[:, 3:] @ z, -1, 1))), 90)
        if spread > MAX_SPREAD or tilt > MAX_TILT:
            self.log_.info(f"Not locked: poses differ by {spread * 100:.1f} cm, {tilt:.1f} deg")
            return None
        self.log_.info(
            f"Port locked from {len(poses)} poses (within {spread * 1000:.1f} mm, {tilt:.1f} deg): "
            f"centre {centre.round(3)}, facing {-z.round(3)}"
        )
        return centre, z

    def scan_for_port(self):
        """Turn wrist_2 slowly until the port is seen and its pose holds still. Returns the lock."""
        home = np.array(self.angles)
        self.wrist_command = home[WRIST_2]
        self.look_after = self.now()
        for offset in SCAN_OFFSETS * SCAN_ROUNDS:
            goal = home.copy()
            goal[WRIST_2] += radians(offset)
            # Only turn as far as MoveIt says is free
            free = self.wrist_command
            for part in np.linspace(self.wrist_command, goal[WRIST_2], 7)[1:]:
                check = home.copy()
                check[WRIST_2] = part
                valid, touching = self.is_valid(check)
                if not valid:
                    self.log_.info(f"Wrist turn limited, would touch: {touching}")
                    break
                free = part
            goal[WRIST_2] = free
            self.log_.info(f"Scanning: wrist_2 to {np.degrees(free):.0f} degrees")

            while self.turn_until_seen(goal):
                self.log_.info("Port seen, holding still")
                for _ in range(LOCK_TRIES):
                    port = self.lock_port()
                    if port is not None:
                        return port
                self.look_after = self.now() + 1.0  # turn on a little before trying again
        raise RuntimeError("No steady port pose. Is rt_live.py running, and can the camera see the port?")

    # ---------------------------------------------------------------- plan
    def solve_ik(self, position, rotation, seed_degrees, avoid_collisions=True):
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
        r.avoid_collisions = avoid_collisions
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

    def reach(self, position, axes):
        """Nearest joint angles (degrees) that put the flange here, and the rotation used."""
        now = np.degrees(self.angles)
        half_turn = np.diag([-1.0, -1.0, 1.0])
        answers = []
        # The gripper may be either way up, and each pose has several solutions
        for rotation in (axes, axes @ half_turn):
            for seed in (now, VIEW):
                angles = self.solve_ik(position, rotation, seed)
                if angles is not None:
                    answers.append((angles, rotation))
        if not answers:
            return None
        return min(answers, key=lambda answer: np.abs(answer[0] - now).max())

    def straight_line(self, start, end, rotation):
        """Joint angles (radians) every STEP metres along a straight line of the flange."""
        count = max(int(np.linalg.norm(end - start) / STEP), 1)
        path = [np.array(self.angles)]
        for position in np.linspace(start, end, count + 1)[1:]:
            # No collision check: the fingertips are meant to end close to the port
            angles = self.solve_ik(position, rotation, np.degrees(path[-1]), avoid_collisions=False)
            if angles is None:
                raise RuntimeError("The arm cannot reach the port in a straight line")
            angles = path[-1] + (np.radians(angles) - path[-1] + np.pi) % (2 * np.pi) - np.pi
            if np.degrees(np.abs(angles - path[-1]).max()) > 15:
                raise RuntimeError("The straight line needs a sudden joint jump, not moving")
            path.append(angles)
        return np.array(path)

    def approach(self, centre, z):
        """Plan around the car to a pose in front of the port, then move straight in."""
        # The square face has no clear "up", so keep the gripper level: x right, y down
        x = np.cross(z, [0.0, 0.0, 1.0])
        x /= np.linalg.norm(x)
        axes = np.column_stack([x, np.cross(z, x), z])
        end = centre - (GRIPPER_LENGTH + GAP) * z

        for straight in STRAIGHTS:
            start = end - straight * z
            answer = self.reach(start, axes)
            if answer is not None:
                break
        else:
            raise RuntimeError("The arm cannot reach a pose in front of the port")
        angles, rotation = answer
        self.go("in front of the port", angles)

        if straight == 0.0:
            return
        path = self.straight_line(start, end, rotation)
        times = np.linspace(0.0, np.linalg.norm(end - start) / STRAIGHT_SPEED, len(path))
        self.log_.info(f"Moving straight in: {np.linalg.norm(end - start) * 100:.0f} cm")
        self.follow(times, path)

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
    def follow(self, times, path):
        """Send the angles (radians, one row per time) on time, then check that the arm arrived."""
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
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in trajectory.points]
        path = np.array([p.positions for p in trajectory.points])
        order = [trajectory.joint_names.index(j) for j in ARM_JOINTS]
        self.follow(times, path[:, order])


def main(args=None):
    rclpy.init(args=args)
    node = PortDemoNode()
    try:
        while rclpy.ok() and node.angles is None:
            rclpy.spin_once(node)

        node.add_fixed_boxes()
        node.check_start()
        node.go("VIEW", VIEW)
        centre, z = node.scan_for_port()  # a snapshot: /port_pose is not used after this

        node.add_truck(node.wait_for("/truck_box"))  # the car, seen from here
        node.approach(centre, z)
        node.log_.info(f"Docked to the port: fingertips {GAP * 100:.0f} cm from its face")
    except RuntimeError as e:
        node.log_.error(str(e))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()


if __name__ == "__main__":
    main()
