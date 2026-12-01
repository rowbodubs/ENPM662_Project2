import argparse
import math
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

NAMES = [
    "ur5_shoulder_pan_joint",
    "ur5_shoulder_lift_joint",
    "ur5_elbow_joint",
    "ur5_wrist_1_joint",
    "ur5_wrist_2_joint",
    "ur5_wrist_3_joint",
]
BASE_FRAME = "base_link"
TOOL_FRAME = "ur5_tool0"
TAG_WAYPOINT = np.array([0.0, 0.0, 0.100])
TOWARD_TAG = np.array([0.0, 0.0, -1.0])
POSITION_TOL = 0.002  # metres
ANGLE_TOL = 2.0  # degrees


class ArmKinematics:
    def __init__(self, xml):
        by_child = {
            joint.find("child").get("link"): joint
            for joint in ET.fromstring(xml).findall("joint")
        }
        self.chain = []
        limits = {}
        link = TOOL_FRAME
        while link != BASE_FRAME:
            joint = by_child[link]
            link = joint.find("parent").get("link")
            origin = joint.find("origin")
            origin = {} if origin is None else origin.attrib
            xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
            rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
            transform[:3, 3] = xyz

            index, axis = None, None
            if joint.get("type") in ("revolute", "continuous"):
                index = NAMES.index(joint.get("name"))
                axis_element = joint.find("axis")
                axis = np.fromstring(
                    axis_element.get("xyz", "1 0 0") if axis_element is not None else "1 0 0",
                    sep=" ",
                )
                axis /= np.linalg.norm(axis)
                limit_element = joint.find("limit")
                limit = {} if limit_element is None else limit_element.attrib
                limits[joint.get("name")] = (
                    float(limit.get("lower", "-6.283")),
                    float(limit.get("upper", "6.283")),
                    float(limit.get("velocity", "0.4")),
                )
            self.chain.append((transform, index, axis))
        self.chain.reverse()
        self.lower, self.upper, self.velocity = np.array([limits[name] for name in NAMES]).T

    def forward(self, angles):
        transform = np.eye(4)
        for origin, index, axis in self.chain:
            transform = transform @ origin
            if index is not None:
                transform[:3, :3] = (
                    transform[:3, :3]
                    @ Rotation.from_rotvec(axis * angles[index]).as_matrix()
                )
        return transform


def tf_matrix(translation, quaternion):
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(
        [quaternion.x, quaternion.y, quaternion.z, quaternion.w]
    ).as_matrix()
    transform[:3, 3] = [translation.x, translation.y, translation.z]
    return transform


def contact_pose(transform, offset, axis):
    orientation = transform[:3, :3]
    return transform[:3, 3] + orientation @ offset, orientation @ axis


def axis_angle(first, second):
    return math.degrees(math.atan2(
        np.linalg.norm(np.cross(first, second)), np.dot(first, second)
    ))


def report_pose(label, tag_to_tool, offset, axis):
    xyz, direction = contact_pose(tag_to_tool, offset, axis)
    lateral = np.linalg.norm(xyz[:2])
    error = axis_angle(direction, TOWARD_TAG)
    print(
        f"{label}: tip [{xyz[0]:.4f}, {xyz[1]:.4f}, {xyz[2]:.4f}] m in tag frame | "
        f"lateral {lateral * 1000:.2f} mm | "
        f"gap error {(xyz[2] - TAG_WAYPOINT[2]) * 1000:+.2f} mm | "
        f"axis error {error:.2f} deg",
        flush=True,
    )
    return np.linalg.norm(xyz - TAG_WAYPOINT) <= POSITION_TOL and error <= ANGLE_TOL


def trace_fixed_tip(arm, current, goal, position_error):
    """Project small joint-space moves onto the fixed tip position."""
    previous = current.copy()
    elapsed = 0.0
    waypoints = []
    speed = np.minimum(arm.velocity, 0.4)
    max_step = math.radians(8.0)
    for _ in range(160):
        remaining = goal - previous
        joint_distance = np.max(np.abs(remaining))
        final_step = joint_distance <= max_step
        if final_step:
            candidate = goal
        else:
            reference = previous + remaining * (max_step / joint_distance)
            lower = np.maximum(arm.lower, previous - max_step)
            upper = np.minimum(arm.upper, previous + max_step)

            def residual(angles):
                return np.r_[position_error(angles), 0.003 * (angles - reference)]

            candidate = least_squares(
                residual, np.clip(reference, lower, upper),
                bounds=(lower, upper), max_nfev=60,
            ).x
            if (
                np.linalg.norm(position_error(candidate)) > POSITION_TOL * 0.25
                or np.linalg.norm(goal - candidate) >= np.linalg.norm(remaining) - 1e-4
            ):
                return None

        delta = candidate - previous
        # The controller interpolates linearly when only positions are supplied.
        if any(
            np.linalg.norm(position_error(previous + fraction * delta)) > POSITION_TOL
            for fraction in (0.25, 0.5, 0.75)
        ):
            max_step *= 0.5
            if max_step < math.radians(0.5):
                return None
            continue
        elapsed += max(0.2, np.max(np.abs(delta) / speed))
        waypoints.append((elapsed, candidate))
        if final_step:
            return waypoints
        previous = candidate
    return None


def plan_alignment(arm, current, base_to_tag, offset, axis):
    tag_to_base = np.linalg.inv(base_to_tag)
    target_xyz = base_to_tag[:3, 3] + base_to_tag[:3, :3] @ TAG_WAYPOINT
    target_axis = base_to_tag[:3, :3] @ TOWARD_TAG

    def pose(angles):
        return contact_pose(arm.forward(angles), offset, axis)

    def position_error(angles):
        return pose(angles)[0] - target_xyz

    start_xyz, start_axis = pose(current)
    if np.linalg.norm(start_xyz - target_xyz) > POSITION_TOL:
        raise RuntimeError("Start with the configured tip at the verified 10 cm waypoint.")
    if axis_angle(start_axis, target_axis) <= ANGLE_TOL:
        report_pose("Already aligned", tag_to_base @ arm.forward(current), offset, axis)
        return []

    def residual(angles):
        xyz, direction = pose(angles)
        return np.r_[
            xyz - target_xyz,
            0.15 * (direction - target_axis),
            0.0001 * (angles - current),
        ]

    # Solve the endpoint first. The approach axis can follow any route during
    # the turn as long as the tip stays inside the waypoint tolerance.
    initial = np.clip(current, arm.lower, arm.upper)
    seeds = [initial]
    for index in (0, 1, 2, 3, 4):
        for sign in (-1.0, 1.0):
            seed = initial.copy()
            seed[index] += sign * math.pi / 2
            seeds.append(np.clip(seed, arm.lower, arm.upper))

    best_score = math.inf
    best_position, best_angle = math.inf, math.inf
    aligned_goals = []
    for seed in seeds:
        solution = least_squares(residual, seed, bounds=(arm.lower, arm.upper), max_nfev=140)
        goal = solution.x
        xyz, direction = pose(goal)
        error = np.linalg.norm(xyz - target_xyz)
        angle = axis_angle(direction, target_axis)
        score = np.hypot(error / POSITION_TOL, angle / ANGLE_TOL)
        if score < best_score:
            best_score, best_position, best_angle = score, error, angle
        if error > POSITION_TOL * 0.25 or angle > ANGLE_TOL * 0.5:
            continue
        if any(np.max(np.abs(goal - known)) < 0.01 for known in aligned_goals):
            continue
        aligned_goals.append(goal)
        waypoints = trace_fixed_tip(arm, initial, goal, position_error)
        if waypoints is not None:
            report_pose("Planned final", tag_to_base @ arm.forward(goal), offset, axis)
            return waypoints

    if aligned_goals:
        raise RuntimeError(
            "Found an aligned endpoint, but could not connect it to this arm posture "
            "while holding the tip at the 10 cm waypoint."
        )
    raise RuntimeError(
        f"No aligned endpoint found at the 10 cm waypoint. "
        f"Closest candidate was off by {best_position * 1000:.2f} mm and {best_angle:.2f} deg."
    )


def plan_raise(arm, current):
    start = arm.forward(current)[:3, 3]
    target = start + np.array([0.0, 0.0, 0.030])

    def residual(angles):
        return np.r_[arm.forward(angles)[:3, 3] - target, 0.002 * (angles - current)]

    solution = least_squares(
        residual, current, bounds=(arm.lower, arm.upper), max_nfev=300
    )
    xyz = arm.forward(solution.x)[:3, 3]
    error = np.linalg.norm(xyz - target)
    print(f"Current XYZ: {start.round(4)} | Target XYZ: {target.round(4)}")
    print(f"Solved XYZ: {xyz.round(4)} | Position error: {error * 1000:.2f} mm")
    if not solution.success or error > 0.005:
        raise RuntimeError("IK did not find a sufficiently accurate solution.")
    return [(5.0, solution.x)]


def run(args):
    import rclpy
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from tf2_ros import TransformException
    from tf2_ros.buffer import Buffer
    from tf2_ros.transform_listener import TransformListener
    from trajectory_msgs.msg import JointTrajectoryPoint

    path = Path(__file__).resolve().parent / "src/project2_base/urdf/robot.urdf.xacro"
    arm = ArmKinematics(subprocess.check_output(["xacro", str(path)], text=True))
    offset = np.asarray(args.tip_offset)
    axis = np.asarray(args.approach_axis)
    axis = axis / np.linalg.norm(axis)

    rclpy.init(args=[])
    node = Node("ur5_ik_demo")
    current = None
    joint_stamp = None

    def state_callback(msg):
        nonlocal current, joint_stamp
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in NAMES):
            angles = np.array([positions[name] for name in NAMES])
            if np.all(np.isfinite(angles)):
                current = angles
                joint_stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)

    def wait_for(read, description, timeout=10.0):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            value = read()
            if value is not None:
                return value
            rclpy.spin_once(node, timeout_sec=0.05)
        raise RuntimeError(f"Timed out waiting for {description}.")

    def lookup(frame):
        try:
            stamped = buffer.lookup_transform(BASE_FRAME, frame, Time())
        except TransformException:
            return None
        transform = stamped.transform
        stamp = (stamped.header.stamp.sec, stamped.header.stamp.nanosec)
        return stamp, tf_matrix(transform.translation, transform.rotation)

    def send_trajectory(waypoints, check_motion=None):
        client = ActionClient(
            node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Arm controller is not available.")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = NAMES
        for elapsed, angles in waypoints:
            nanoseconds = round(elapsed * 1e9)
            sec, nanosec = divmod(nanoseconds, 10**9)
            point = JointTrajectoryPoint()
            point.positions = angles.tolist()
            point.time_from_start = Duration(sec=sec, nanosec=nanosec)
            goal.trajectory.points.append(point)
        future = client.send_goal_async(goal)
        handle = wait_for(lambda: future.result() if future.done() else None, "trajectory acceptance")
        if not handle.accepted:
            raise RuntimeError("Trajectory goal was rejected.")
        print("IK trajectory accepted. Moving arm...", flush=True)
        result_future = handle.get_result_async()
        timeout = max(20.0, 4.0 * waypoints[-1][0] + 5.0)

        def read_result():
            if check_motion is not None:
                check_motion()
            return result_future.result() if result_future.done() else None

        try:
            result = wait_for(read_result, "trajectory result", timeout)
        except (RuntimeError, KeyboardInterrupt):
            if rclpy.ok():
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=2.0)
            raise
        if (
            result.status != GoalStatus.STATUS_SUCCEEDED
            or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL
        ):
            raise RuntimeError(
                f"Controller returned status {result.status}, "
                f"code {result.result.error_code}: {result.result.error_string}"
            )

    def verify_alignment(after_stamp):
        previous_stamp = after_stamp
        for sample in range(1, 4):
            def read_sample():
                tag = lookup(args.tag_frame)
                tool = lookup(TOOL_FRAME)
                if tag is not None and tool is not None and tool[0] > previous_stamp:
                    return tool[0], np.linalg.inv(tag[1]) @ tool[1]
                return None

            previous_stamp, tag_to_tool = wait_for(read_sample, "a new tool and tag TF reading")
            if not report_pose(f"Measured {sample}/3", tag_to_tool, offset, axis):
                raise RuntimeError("Measured tip position or axis is outside tolerance.")
        print("Alignment passed on three consecutive TF readings.", flush=True)

    listener = None
    try:
        node.create_subscription(JointState, "/joint_states", state_callback, 10)
        if not args.align_tag:
            start = wait_for(lambda: current, "UR5 joint states")
            send_trajectory(plan_raise(arm, start))
            return

        buffer = Buffer()
        listener = TransformListener(buffer, node)
        _, base_to_tag = wait_for(lambda: lookup(args.tag_frame), f"TF for {args.tag_frame}")
        _, base_to_tool = wait_for(lambda: lookup(TOOL_FRAME), f"TF for {TOOL_FRAME}")
        tag_to_tool = np.linalg.inv(base_to_tag) @ base_to_tool
        report_pose("Current", tag_to_tool, offset, axis)
        tip, _ = contact_pose(tag_to_tool, offset, axis)
        if np.linalg.norm(tip - TAG_WAYPOINT) > POSITION_TOL:
            raise RuntimeError("TF places the configured tip outside the verified 10 cm waypoint.")
        start = wait_for(lambda: current, "UR5 joint states")
        start_stamp = joint_stamp
        waypoints = plan_alignment(arm, start, base_to_tag, offset, axis)
        if not args.execute:
            print(f"Dry run: {len(waypoints)} trajectory points. No motion sent.", flush=True)
            return

        if waypoints:
            actual_start = wait_for(
                lambda: current if joint_stamp > start_stamp else None,
                "fresh UR5 joint states",
            )
            if np.max(np.abs(actual_start - start)) > 0.005:
                raise RuntimeError("Arm moved during planning. Run alignment again from the waypoint.")
            _, latest_tag = wait_for(lambda: lookup(args.tag_frame), f"TF for {args.tag_frame}")
            tag_change = Rotation.from_matrix(base_to_tag[:3, :3].T @ latest_tag[:3, :3])
            if (
                np.linalg.norm(latest_tag[:3, 3] - base_to_tag[:3, 3]) > POSITION_TOL
                or math.degrees(tag_change.magnitude()) > ANGLE_TOL
            ):
                raise RuntimeError("Tag moved during planning. Alignment requires a stationary tag.")
            max_deviation = 0.0

            def check_motion():
                nonlocal max_deviation
                tag = lookup(args.tag_frame)
                tool = lookup(TOOL_FRAME)
                if tag is None or tool is None:
                    raise RuntimeError("Lost tool or tag TF during alignment.")
                tip, _ = contact_pose(np.linalg.inv(tag[1]) @ tool[1], offset, axis)
                max_deviation = max(max_deviation, np.linalg.norm(tip - TAG_WAYPOINT))
                if max_deviation > POSITION_TOL:
                    raise RuntimeError(
                        f"Tip drift reached {max_deviation * 1000:.2f} mm during alignment. "
                        "Requested trajectory cancellation."
                    )

            send_trajectory(waypoints, check_motion)
            print(f"Maximum measured drift during rotation: {max_deviation * 1000:.2f} mm")
        stamp, _ = wait_for(lambda: lookup(TOOL_FRAME), f"TF for {TOOL_FRAME}")
        verify_alignment(stamp)
    finally:
        if listener is not None:
            listener.unregister()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description="UR5 IK demo for the Project 2 Gazebo arm.")
    parser.add_argument("--align-tag", action="store_true", help="Plan alignment at the 10 cm waypoint.")
    parser.add_argument("--execute", action="store_true", help="Send the alignment to the arm controller.")
    parser.add_argument("--tag-frame", default="tag36h11:0")
    parser.add_argument("--tip-offset", type=float, nargs=3, default=(0.0, 0.0, 0.0),
                        metavar=("X", "Y", "Z"), help="Contact point in ur5_tool0 coordinates, in metres.")
    parser.add_argument("--approach-axis", type=float, nargs=3, default=(0.0, 0.0, 1.0),
                        metavar=("X", "Y", "Z"), help="Approach direction in ur5_tool0 coordinates.")
    args = parser.parse_args()
    if args.execute and not args.align_tag:
        parser.error("--execute requires --align-tag")
    if not np.all(np.isfinite(args.tip_offset)):
        parser.error("--tip-offset must contain finite numbers")
    if not np.all(np.isfinite(args.approach_axis)) or np.linalg.norm(args.approach_axis) == 0:
        parser.error("--approach-axis must be a finite, nonzero vector")
    try:
        run(args)
    except (RuntimeError, KeyError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
