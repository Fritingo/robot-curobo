#!/usr/bin/env python3
"""Persistent cuRobo v2 ROS 2 MotionPlanner server with zero-rewarmup query serving."""

from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
from curobo.types import DeviceCfg, GoalToolPose, JointState

DEFAULT_SCENARIO = os.environ.get(
    "E2E_SCENARIO_YAML",
    "/workspace/robot-infra/examples/e2e_custom_arm/spec/scenario_targets.yaml",
)
JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]


class CuroboPlannerServer(Node):
    """Persistent ROS 2 server that warms up cuRobo MotionPlanner once and serves JSON queries."""

    def __init__(self, robot_cfg_path: str, scenario: dict) -> None:
        super().__init__("curobo_planner_server")
        self.device_cfg = DeviceCfg()
        obs = scenario["obstacle"]
        obs_pose = [float(v) for v in obs["position"]] + [1.0, 0.0, 0.0, 0.0]
        world_cfg = {
            "cuboid": {
                obs["name"]: {
                    "dims": [float(v) for v in obs["size"]],
                    "pose": obs_pose,
                },
            }
        }
        t0 = time.monotonic()
        cfg = MotionPlannerCfg.create(robot=robot_cfg_path, scene_model=world_cfg)
        self.planner = MotionPlanner(cfg)
        self.planner.warmup(enable_graph=True)
        self.warmup_ms = round((time.monotonic() - t0) * 1000.0, 2)
        self.get_logger().info(f"MotionPlanner warmed up once in {self.warmup_ms} ms")

        self.resp_pub = self.create_publisher(String, "/curobo/plan_response", 10)
        self.traj_pub = self.create_publisher(JointTrajectory, "/curobo/joint_trajectory", 10)
        self.req_sub = self.create_subscription(String, "/curobo/plan_request", self._on_request, 10)

    def plan_query(self, start_q: list[float], target_q: list[float]) -> dict:
        """Plan a single pose-to-pose trajectory using the pre-warmed MotionPlanner."""
        t0 = time.monotonic()
        start_state = JointState.from_position(
            self.device_cfg.to_device([start_q]), joint_names=JOINT_NAMES
        )
        seed_q = JointState.from_position(
            self.device_cfg.to_device([target_q]), joint_names=JOINT_NAMES
        )
        kin_out = self.planner.ik_solver.kinematics.compute_kinematics(seed_q)
        ee_pose = kin_out.tool_poses.get_link_pose("ee_link")
        goal_pose = GoalToolPose.from_poses({"ee_link": ee_pose})
        result = self.planner.plan_pose(goal_pose, start_state)
        plan_ms = round((time.monotonic() - t0) * 1000.0, 2)
        success = bool(result is not None and result.success.item())

        traj_pts: list[list[float]] = []
        dt = 0.02
        if success:
            plan_js = None
            if hasattr(result, "get_interpolated_plan"):
                try:
                    plan_js = result.get_interpolated_plan()
                except Exception:
                    plan_js = None
            if plan_js is None:
                plan_js = getattr(result, "interpolated_trajectory", None) or getattr(result, "js_solution", None)
            if plan_js is not None:
                dt_val = getattr(plan_js, "dt", None)
                if dt_val is not None:
                    try:
                        dt = float(dt_val.item() if hasattr(dt_val, "item") else dt_val)
                    except Exception:
                        dt = 0.02
                pos_tensor = plan_js.position.reshape(-1, len(JOINT_NAMES)).detach().cpu()
                last_tstep = getattr(result, "interpolated_last_tstep", None)
                if last_tstep is not None and not hasattr(result, "get_interpolated_plan"):
                    try:
                        n_valid = int(last_tstep.item() if hasattr(last_tstep, "item") else last_tstep)
                        if n_valid > 0:
                            pos_tensor = pos_tensor[:n_valid]
                    except Exception:
                        pass
                traj_pts = pos_tensor.tolist()

        return {
            "success": success,
            "plan_ms": plan_ms,
            "warmup_ms": self.warmup_ms,
            "waypoints": len(traj_pts),
            "dt": dt,
            "trajectory": traj_pts,
        }

    def _on_request(self, msg: String) -> None:
        try:
            req = json.loads(msg.data)
            req_id = req.get("id", "unknown")
            start_q = [float(v) for v in req.get("start_q", [0.0, -0.5, 1.0, 0.0, 0.5, 0.0])]
            target_q = [float(v) for v in req["target_q"]]
            res = self.plan_query(start_q, target_q)
            res["id"] = req_id

            if res["success"] and res["trajectory"]:
                traj_msg = JointTrajectory()
                traj_msg.joint_names = JOINT_NAMES
                dt = res["dt"]
                for i, q in enumerate(res["trajectory"]):
                    pt = JointTrajectoryPoint()
                    pt.positions = [float(v) for v in q]
                    sec = int((i + 1) * dt)
                    nsec = int(((i + 1) * dt - sec) * 1e9)
                    pt.time_from_start.sec = sec
                    pt.time_from_start.nanosec = nsec
                    traj_msg.points.append(pt)
                self.traj_pub.publish(traj_msg)

            out_msg = String()
            out_msg.data = json.dumps(res)
            self.resp_pub.publish(out_msg)
        except Exception as exc:
            err_msg = String()
            err_msg.data = json.dumps({"success": False, "error": str(exc)})
            self.resp_pub.publish(err_msg)


def run_self_test(robot_cfg_path: str, scenario: dict) -> int:
    """Run 3 consecutive planning queries over ROS 2 topics with zero re-warmup."""
    rclpy.init()
    server = CuroboPlannerServer(robot_cfg_path, scenario)
    client = rclpy.create_node("curobo_planner_self_test_client")
    responses: list[dict] = []

    def _on_resp(msg: String) -> None:
        responses.append(json.loads(msg.data))

    sub = client.create_subscription(String, "/curobo/plan_response", _on_resp, 10)
    pub = client.create_publisher(String, "/curobo/plan_request", 10)
    _ = sub

    # Allow DDS discovery
    for _ in range(10):
        rclpy.spin_once(server, timeout_sec=0.05)
        rclpy.spin_once(client, timeout_sec=0.05)

    targets = scenario["targets"][:3]
    current_q = [0.0, -0.5, 1.0, 0.0, 0.5, 0.0]
    results = []
    for idx, tgt in enumerate(targets):
        req_msg = String()
        req_msg.data = json.dumps({
            "id": f"q{idx + 1}_{tgt['name']}",
            "start_q": current_q,
            "target_q": [float(v) for v in tgt["seed_q"]],
        })
        pub.publish(req_msg)
        deadline = time.monotonic() + 10.0
        before_len = len(responses)
        while len(responses) == before_len and time.monotonic() < deadline:
            rclpy.spin_once(server, timeout_sec=0.01)
            rclpy.spin_once(client, timeout_sec=0.01)
        if len(responses) > before_len:
            r = responses[-1]
            results.append({
                "id": r.get("id"),
                "success": r.get("success"),
                "plan_ms": r.get("plan_ms"),
                "waypoints": r.get("waypoints"),
            })
            if r.get("trajectory"):
                current_q = r["trajectory"][-1]

    print(json.dumps({"warmup_ms": server.warmup_ms, "queries": results}, indent=2))
    server.destroy_node()
    client.destroy_node()
    rclpy.shutdown()
    return 0 if len(results) == len(targets) and all(r.get("success") for r in results) else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="Persistent cuRobo v2 ROS 2 planner server")
    parser.add_argument("--robot-cfg", default="/tmp/curobo_e2e/custom_arm_curobo.yml")
    parser.add_argument("--scenario", default=DEFAULT_SCENARIO)
    parser.add_argument("--self-test", action="store_true", help="Run 3 consecutive queries and exit")
    args = parser.parse_args()

    scenario = yaml.safe_load(Path(args.scenario).read_text(encoding="utf-8"))
    if args.self_test:
        return run_self_test(args.robot_cfg, scenario)

    rclpy.init()
    node = CuroboPlannerServer(args.robot_cfg, scenario)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
