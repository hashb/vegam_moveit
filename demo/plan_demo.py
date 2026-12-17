#!/usr/bin/env python3
"""Plan and execute Panda arm moves through move_group (OMPL + Vegam).

Adds an obstacle so OMPL returns multi-waypoint paths with corners for Vegam
to blend, swings the arm over it, then plans to two random collision-free
goal states (like "random valid" in the RViz MotionPlanning panel). Writes
each executed trajectory to /out/trajectories.json.
"""
import json
import random
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningScene,
)
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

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
# Wall-clock time the screen recording started, so moves can be captioned.
T0 = float(os.environ.get("DEMO_T0", time.time()))


class Demo(Node):
    def __init__(self):
        super().__init__("vegam_demo")
        self.move = ActionClient(self, MoveGroup, "move_action")
        self.scene = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        self.validity = self.create_client(GetStateValidity, "check_state_validity")
        self.fk = self.create_client(GetPositionFK, "compute_fk")

    def wait_ready(self):
        if not self.move.wait_for_server(timeout_sec=120.0):
            raise RuntimeError("move_group action server not available")
        for client in (self.scene, self.validity, self.fk):
            if not client.wait_for_service(timeout_sec=60.0):
                raise RuntimeError(f"{client.srv_name} not available")

    def call(self, client, req):
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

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

    def go(self, name, positions, attempts=10):
        """Plan and execute; replan on failure, as a user would press Plan again."""
        for attempt in range(1, attempts + 1):
            t0 = time.time() - T0
            out = self._go_once(name, positions)
            if out is not None:
                out["wall_start"] = t0
                out["attempt"] = attempt
                return out
            self.get_logger().warn(f"{name}: attempt {attempt} failed, replanning")
        raise RuntimeError(f"move to {name} failed {attempts} times")

    def _go_once(self, name, positions):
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
        goal.planning_options.plan_only = False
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
            f"{name}: error_code={code} points={len(pts)} duration={duration:.3f}s "
            f"planning_time={result.planning_time:.3f}s")
        if code != MoveItErrorCodes.SUCCESS:
            return None
        return {
            "name": name,
            "joint_names": list(traj.joint_names),
            "t": [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in pts],
            "q": [list(p.positions) for p in pts],
            "qd": [list(p.velocities) for p in pts],
            "qdd": [list(p.accelerations) for p in pts],
            "planning_time": result.planning_time,
        }


def main():
    rclpy.init()
    node = Demo()
    node.wait_ready()
    time.sleep(float(os.environ.get("DEMO_START_DELAY", "2")))
    results = []
    # Start from "ready" so the first move begins where the arm does.
    node.go("ready", READY)
    node.add_obstacle()
    time.sleep(1.5)
    rng = random.Random(SEED)
    for name, q, chart in GOALS:
        if q is None:
            q = node.random_valid_goal(rng)
            node.get_logger().info(f"{name}: goal {[round(v, 3) for v in q]}")
        out = node.go(name, q)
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
