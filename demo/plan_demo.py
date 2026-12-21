#!/usr/bin/env python3
"""Plan and execute Panda arm moves through move_group (OMPL + Vegam).

Adds an obstacle so OMPL returns multi-waypoint paths with corners for Vegam
to blend, swings the arm over it, then plans to two random collision-free
goal states (like "random valid" in the RViz MotionPlanning panel).

Plans first (plan_only=True), evaluates dense URDF forward kinematics to
publish the end-effector path (/ee_path) and active trajectory plot data
(/demo/active_trajectory), pauses briefly so the path and plot appear at
t = 0, then executes via /execute_trajectory while publishing execution
state transitions on /demo/exec_state. Writes each executed trajectory to
/out/trajectories.json.
"""
import json
import math
import os
import random
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningScene,
    RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
LEFT = [1.35, 0.35, 0.0, -1.75, 0.0, 2.1, 0.785]
RIGHT = [-1.35, 0.35, 0.0, -1.75, 0.0, 2.1, 0.785]
# Joint limits from the Panda URDF, shrunk by a small margin for random goals.
BOUNDS = [(-2.8973, 2.8973), (-1.7628, 1.7628), (-2.8973, 2.8973), (-3.0718, -0.0698),
          (-2.8973, 2.8973), (-0.0175, 3.7525), (-2.8973, 2.8973)]
# (name, goal, chart it on the page). None = a random collision-free goal.
GOALS = [
    ("ready → left", LEFT, False),
    ("left → right", RIGHT, True),
    ("right → left", LEFT, True),
    ("left → random A", None, True),
    ("random A → random B", None, True),
    ("random B → ready", READY, False),
]
SEED = int(os.environ.get("DEMO_SEED", "7"))
MAX_JERK = float(os.environ.get("DEMO_MAX_JERK", "50"))
OUT = os.environ.get("DEMO_OUT", "/out")
TCP_Z = float(os.environ.get("DEMO_TCP_Z", "0.1034"))
# Wall-clock time the screen recording started, so moves can be captioned.
T0 = float(os.environ.get("DEMO_T0", time.time()))


def _rpy_to_rot(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _rodrigues(axis, angle):
    axis = np.asarray(axis, dtype=np.float64)
    n = np.linalg.norm(axis)
    if n < 1e-12:
        return np.eye(3)
    ux, uy, uz = axis / n
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0.0, -uz, uy], [uz, 0.0, -ux], [-uy, ux, 0.0]])
    return np.eye(3) + s * k + (1.0 - c) * (k @ k)


class UrdfFK:
    """Fast exact forward kinematics from URDF XML along a single link chain."""

    def __init__(self, urdf_xml, root_link="panda_link0", tip_link="panda_hand", tcp_z=TCP_Z):
        root = ET.fromstring(urdf_xml)
        by_child = {}
        for j in root.findall("joint"):
            child_el = j.find("child")
            parent_el = j.find("parent")
            if child_el is None or parent_el is None:
                continue
            origin_el = j.find("origin")
            xyz = [0.0, 0.0, 0.0]
            rpy = [0.0, 0.0, 0.0]
            if origin_el is not None:
                if origin_el.get("xyz"):
                    xyz = [float(v) for v in origin_el.get("xyz").split()]
                if origin_el.get("rpy"):
                    rpy = [float(v) for v in origin_el.get("rpy").split()]
            axis_el = j.find("axis")
            axis = [float(v) for v in axis_el.get("xyz").split()] if axis_el is not None else [1.0, 0.0, 0.0]
            t_origin = np.eye(4)
            t_origin[:3, :3] = _rpy_to_rot(*rpy)
            t_origin[:3, 3] = xyz
            by_child[child_el.get("link")] = {
                "name": j.get("name"),
                "parent": parent_el.get("link"),
                "type": j.get("type"),
                "t_origin": t_origin,
                "axis": np.asarray(axis, dtype=np.float64),
            }

        chain = []
        link = tip_link
        while link != root_link:
            if link not in by_child:
                raise RuntimeError(f"URDF FK chain broken at link '{link}' (root='{root_link}')")
            info = by_child[link]
            chain.append(info)
            link = info["parent"]
        chain.reverse()
        self.chain = chain
        self.tcp_z = float(tcp_z)

    def hand_transform(self, joint_map):
        t = np.eye(4)
        for info in self.chain:
            t = t @ info["t_origin"]
            jtype = info["type"]
            if jtype in ("revolute", "continuous"):
                angle = float(joint_map.get(info["name"], 0.0))
                t_q = np.eye(4)
                t_q[:3, :3] = _rodrigues(info["axis"], angle)
                t = t @ t_q
            elif jtype == "prismatic":
                dist = float(joint_map.get(info["name"], 0.0))
                t_q = np.eye(4)
                t_q[:3, 3] = info["axis"] * dist
                t = t @ t_q
        return t

    def hand_and_tcp(self, joint_names, positions):
        jmap = dict(zip(joint_names, positions))
        t = self.hand_transform(jmap)
        p_hand = t[:3, 3]
        p_tcp = p_hand + t[:3, :3] @ np.array([0.0, 0.0, self.tcp_z])
        return p_hand, p_tcp


def sample_dense_tcp_path(fk, joint_names, q_rows, max_step=0.015, min_dist=2e-4):
    """Evaluate FK at every trajectory sample and subdivide large joint jumps."""
    if not q_rows:
        return []
    raw = []
    for i, q in enumerate(q_rows):
        if i > 0:
            q_prev = q_rows[i - 1]
            max_dq = max(abs(a - b) for a, b in zip(q, q_prev))
            if max_dq > max_step:
                steps = int(math.ceil(max_dq / max_step))
                for s in range(1, steps):
                    u = s / steps
                    q_mid = [b + u * (a - b) for a, b in zip(q, q_prev)]
                    raw.append(fk.hand_and_tcp(joint_names, q_mid)[1])
        raw.append(fk.hand_and_tcp(joint_names, q)[1])

    # Deduplicate near-identical consecutive points (prevents Ogre LINE_STRIP artifacts).
    dedup = [raw[0]]
    min_d2 = min_dist * min_dist
    for p in raw[1:-1]:
        d = p - dedup[-1]
        if float(np.dot(d, d)) >= min_d2:
            dedup.append(p)
    if len(raw) > 1:
        d = raw[-1] - dedup[-1]
        if float(np.dot(d, d)) >= 1e-12:
            dedup.append(raw[-1])
        elif len(dedup) == 1:
            dedup.append(raw[-1])
    return dedup


class Demo(Node):
    def __init__(self):
        super().__init__("vegam_demo")
        self.move = ActionClient(self, MoveGroup, "move_action")
        self.execute = ActionClient(self, ExecuteTrajectory, "execute_trajectory")
        self.scene = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        self.validity = self.create_client(GetStateValidity, "check_state_validity")
        self.fk = self.create_client(GetPositionFK, "compute_fk")

        latched = QoSProfile(
            depth=5,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.ee_pub = self.create_publisher(MarkerArray, "/ee_path", latched)
        self.traj_pub = self.create_publisher(String, "/demo/active_trajectory", latched)
        self.state_pub = self.create_publisher(String, "/demo/exec_state", latched)
        self._robot_description = None
        self.create_subscription(String, "/robot_description", self._on_robot_desc, latched)
        self.urdf_fk = None
        self._seq = 0

    def _on_robot_desc(self, msg):
        if self._robot_description is None and msg.data:
            self._robot_description = msg.data

    def wait_ready(self):
        if not self.move.wait_for_server(timeout_sec=120.0):
            raise RuntimeError("move_group action server not available")
        if not self.execute.wait_for_server(timeout_sec=120.0):
            raise RuntimeError("execute_trajectory action server not available")
        for client in (self.scene, self.validity, self.fk):
            if not client.wait_for_service(timeout_sec=60.0):
                raise RuntimeError(f"{client.srv_name} not available")
        deadline = time.time() + 60.0
        while self._robot_description is None:
            if time.time() > deadline:
                raise RuntimeError("/robot_description not received")
            rclpy.spin_once(self, timeout_sec=0.1)
        self.urdf_fk = UrdfFK(self._robot_description, "panda_link0", "panda_hand", TCP_Z)
        self.get_logger().info(
            f"URDF FK ready: {len(self.urdf_fk.chain)} joints from panda_link0 to panda_hand, "
            f"tcp_z={TCP_Z:.4f} m"
        )

    def call(self, client, req):
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def _verify_fk_sample(self, name, joint_names, positions):
        p_urdf, _ = self.urdf_fk.hand_and_tcp(joint_names, positions)
        state = RobotState()
        state.joint_state.name = list(joint_names)
        state.joint_state.position = list(positions)
        req = GetPositionFK.Request(fk_link_names=["panda_hand"], robot_state=state)
        req.header.frame_id = "panda_link0"
        res = self.call(self.fk, req)
        if not res.pose_stamped:
            raise RuntimeError(f"{name}: MoveIt compute_fk returned no poses")
        pm = res.pose_stamped[0].pose.position
        p_moveit = np.array([pm.x, pm.y, pm.z], dtype=np.float64)
        err = float(np.linalg.norm(p_urdf - p_moveit))
        self.get_logger().info(f"{name}: UrdfFK vs MoveIt compute_fk error = {err:.6e} m")
        if err >= 1e-4:
            raise RuntimeError(f"{name}: UrdfFK mismatch {err:.6e} m >= 1e-4 m")

    def _publish_ee_path(self, tcp_points):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        line = Marker()
        line.header.frame_id = "panda_link0"
        line.header.stamp = stamp
        line.ns = "ee_path"
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.008
        line.color.r, line.color.g, line.color.b, line.color.a = 0.20, 0.82, 1.0, 0.96
        line.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in tcp_points]
        arr.markers.append(line)

        bead = Marker()
        bead.header.frame_id = "panda_hand"
        bead.header.stamp = stamp
        bead.ns = "ee_path"
        bead.id = 1
        bead.type = Marker.SPHERE
        bead.action = Marker.ADD
        bead.pose.position.z = TCP_Z
        bead.pose.orientation.w = 1.0
        bead.scale.x = bead.scale.y = bead.scale.z = 0.020
        bead.color.r, bead.color.g, bead.color.b, bead.color.a = 0.95, 1.0, 0.98, 1.0
        arr.markers.append(bead)

        start = Marker()
        start.header.frame_id = "panda_link0"
        start.header.stamp = stamp
        start.ns = "ee_path"
        start.id = 2
        start.type = Marker.SPHERE
        start.action = Marker.ADD
        start.pose.position = Point(
            x=float(tcp_points[0][0]), y=float(tcp_points[0][1]), z=float(tcp_points[0][2])
        )
        start.pose.orientation.w = 1.0
        start.scale.x = start.scale.y = start.scale.z = 0.016
        start.color.r, start.color.g, start.color.b, start.color.a = 0.20, 0.82, 1.0, 0.75
        arr.markers.append(start)

        goal = Marker()
        goal.header.frame_id = "panda_link0"
        goal.header.stamp = stamp
        goal.ns = "ee_path"
        goal.id = 3
        goal.type = Marker.SPHERE
        goal.action = Marker.ADD
        goal.pose.position = Point(
            x=float(tcp_points[-1][0]), y=float(tcp_points[-1][1]), z=float(tcp_points[-1][2])
        )
        goal.pose.orientation.w = 1.0
        goal.scale.x = goal.scale.y = goal.scale.z = 0.018
        goal.color.r, goal.color.g, goal.color.b, goal.color.a = 0.15, 0.92, 0.60, 0.95
        arr.markers.append(goal)

        self.ee_pub.publish(arr)

    def _publish_state(self, seq, state):
        self.state_pub.publish(String(data=json.dumps({"seq": seq, "state": state})))

    def random_valid_goal(self, rng, tries=500):
        """A random joint state that is collision-free (pillar included) and
        keeps every link above the floor, which the scene does not model."""
        links = [f"panda_link{i}" for i in range(2, 8)] + ["panda_hand"]
        for _ in range(tries):
            q = [rng.uniform(lo + 0.1, hi - 0.1) for lo, hi in BOUNDS]
            state = RobotState()
            state.joint_state.name = JOINTS
            state.joint_state.position = q
            req = GetStateValidity.Request(robot_state=state, group_name="panda_arm")
            if not self.call(self.validity, req).valid:
                continue
            fk = GetPositionFK.Request(fk_link_names=links, robot_state=state)
            fk.header.frame_id = "panda_link0"
            poses = self.call(self.fk, fk).pose_stamped
            if poses and min(p.pose.position.z for p in poses) > 0.12:
                return q
        raise RuntimeError("no random valid goal found")

    def add_obstacle(self):
        box = CollisionObject()
        box.header.frame_id = "panda_link0"
        box.id = "pillar"
        shape = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.12, 0.12, 0.9])
        pose = Pose()
        pose.position.x, pose.position.z = 0.55, 0.45
        pose.orientation.w = 1.0
        box.primitives.append(shape)
        box.primitive_poses.append(pose)
        box.operation = CollisionObject.ADD
        req = ApplyPlanningScene.Request()
        req.scene = PlanningScene(is_diff=True)
        req.scene.world.collision_objects.append(box)
        future = self.scene.call_async(req)
        rclpy.spin_until_future_complete(self, future)

    def go(self, name, positions, attempts=10, publish_viz=True):
        """Plan and execute; replan on failure, as a user would press Plan again."""
        for attempt in range(1, attempts + 1):
            out = self._go_once(name, positions, publish_viz=publish_viz)
            if out is not None:
                out["attempt"] = attempt
                return out
            self.get_logger().warn(f"{name}: attempt {attempt} failed, replanning")
        raise RuntimeError(f"move to {name} failed {attempts} times")

    def _go_once(self, name, positions, publish_viz=True):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = "panda_arm"
        r.pipeline_id = "ompl"
        r.planner_id = "RRTConnectkConfigDefault"
        r.num_planning_attempts = 1
        r.allowed_planning_time = 5.0
        r.max_velocity_scaling_factor = 1.0
        r.max_acceleration_scaling_factor = 1.0
        c = Constraints()
        for joint, value in zip(JOINTS, positions):
            c.joint_constraints.append(
                JointConstraint(joint_name=joint, position=value,
                                tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0))
        r.goal_constraints.append(c)
        goal.planning_options.plan_only = True
        goal.planning_options.replan = False

        send = self.move.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            raise RuntimeError(f"goal {name} rejected")
        res_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        result = res_future.result().result
        code = result.error_code.val
        traj = result.planned_trajectory.joint_trajectory
        pts = traj.points
        duration = (pts[-1].time_from_start.sec + pts[-1].time_from_start.nanosec * 1e-9) if pts else 0.0
        self.get_logger().info(
            f"{name}: plan error_code={code} points={len(pts)} duration={duration:.3f}s "
            f"planning_time={result.planning_time:.3f}s")
        if code != MoveItErrorCodes.SUCCESS or not pts:
            return None

        joint_names = list(traj.joint_names)
        t_list = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in pts]
        q_list = [list(p.positions) for p in pts]
        qd_list = [list(p.velocities) for p in pts]
        qdd_list = [list(p.accelerations) for p in pts]

        seq = None
        wall_start = time.time() - T0
        if publish_viz:
            self._verify_fk_sample(name, joint_names, q_list[0])
            tcp_points = sample_dense_tcp_path(self.urdf_fk, joint_names, q_list)
            self._publish_ee_path(tcp_points)
            self.get_logger().info(f"{name}: published {len(tcp_points)} dense FK EE path points")

            self._seq += 1
            seq = self._seq
            payload = {
                "seq": seq,
                "name": name,
                "joint_names": joint_names,
                "max_jerk": MAX_JERK,
                "t": t_list,
                "q": q_list,
                "qd": qd_list,
                "qdd": qdd_list,
            }
            self.traj_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
            self._publish_state(seq, "planned")
            wall_start = time.time() - T0
            time.sleep(0.25)

        exec_goal = ExecuteTrajectory.Goal(trajectory=result.planned_trajectory)
        ex_send = self.execute.send_goal_async(exec_goal)
        rclpy.spin_until_future_complete(self, ex_send)
        ex_handle = ex_send.result()
        if not ex_handle.accepted:
            self.get_logger().warn(f"{name}: execute goal rejected")
            return None
        if publish_viz:
            self._publish_state(seq, "executing")
        ex_res_future = ex_handle.get_result_async()
        rclpy.spin_until_future_complete(self, ex_res_future)
        ex_code = ex_res_future.result().result.error_code.val
        self.get_logger().info(f"{name}: exec error_code={ex_code}")
        if ex_code != MoveItErrorCodes.SUCCESS:
            if publish_viz:
                self._publish_state(seq, "done")
            return None
        if publish_viz:
            self._publish_state(seq, "done")

        return {
            "name": name,
            "joint_names": joint_names,
            "t": t_list,
            "q": q_list,
            "qd": qd_list,
            "qdd": qdd_list,
            "planning_time": result.planning_time,
            "wall_start": wall_start,
        }


def main():
    rclpy.init()
    node = Demo()
    node.wait_ready()
    time.sleep(float(os.environ.get("DEMO_START_DELAY", "2")))
    results = []
    # Start from "ready" so the first move begins where the arm does.
    node.go("ready", READY, publish_viz=False)
    node.add_obstacle()
    time.sleep(1.5)
    rng = random.Random(SEED)
    for name, q, chart in GOALS:
        if q is None:
            q = node.random_valid_goal(rng)
            node.get_logger().info(f"{name}: goal {[round(v, 3) for v in q]}")
        out = node.go(name, q, publish_viz=True)
        out["chart"] = chart
        out["max_jerk"] = MAX_JERK
        results.append(out)
        time.sleep(1.5)
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "trajectories.json"), "w") as f:
        json.dump(results, f, ensure_ascii=False)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:  # noqa: BLE001
        print(f"demo failed: {exc}", file=sys.stderr)
        sys.exit(1)
