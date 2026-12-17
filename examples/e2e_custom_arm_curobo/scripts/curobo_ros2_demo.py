#!/usr/bin/env python3
"""ROS 2 Jazzy + cuRobo v2 MotionPlanner closed-loop & plan-only E2E demo node."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
import threading
import time
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose as RosPose
from moveit_msgs.msg import CollisionObject, PlanningScene, RobotState
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState as RosJointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
from curobo.types import DeviceCfg, GoalToolPose, JointState


DEFAULT_E2E_DIR = os.environ.get(
    "E2E_CUSTOM_ARM_DIR", "/workspace/robot-infra/examples/e2e_custom_arm"
)
DEFAULT_SCENARIO = os.environ.get(
    "E2E_SCENARIO_YAML", f"{DEFAULT_E2E_DIR}/spec/scenario_targets.yaml"
)
PHASE_MARKER_FILE = "/tmp/curobo_e2e/phase_marker.txt"
RECORD_STATE_FILE = "/tmp/curobo_e2e/record_state.txt"
METRICS_OUT = "/tmp/curobo_e2e/curobo_metrics.json"
PROBE_OUT = "/tmp/curobo_e2e/curobo_advanced_probe.json"


class CuroboRos2Demo(Node):
    """Plans collision-free trajectories with cuRobo v2 and dispatches to FollowJointTrajectory."""

    def __init__(self, robot_cfg_path: str, scenario: dict, mode: str) -> None:
        super().__init__(
            "curobo_ros2_demo",
            parameter_overrides=[
                Parameter("use_sim_time", Parameter.Type.BOOL, mode == "closed-loop")
            ],
        )
        self.mode = mode
        self.scenario = scenario
        self.cb_group = ReentrantCallbackGroup()
        self.joint_lock = threading.Lock()
        self.latest_js: RosJointState | None = None

        marker_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.marker_pub = self.create_publisher(MarkerArray, "/e2e/target_markers", marker_qos)
        self.scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)
        self.cmd_pub = self.create_publisher(RosJointState, "/joint_command", 10)
        self.traj_pub = self.create_publisher(JointTrajectory, "/curobo/joint_trajectory", 10)
        self.js_sub = self.create_subscription(
            RosJointState, "/joint_states", self._on_joint_state, 10, callback_group=self.cb_group
        )
        self.traj_client = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory", callback_group=self.cb_group
        )
        self.validity_client = self.create_client(
            GetStateValidity, "/check_state_validity", callback_group=self.cb_group
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        obs = scenario["obstacle"]
        obs_pose = [float(v) for v in obs["position"]] + [1.0, 0.0, 0.0, 0.0]
        world_cfg = {
            "cuboid": {
                obs["name"]: {
                    "dims": [float(v) for v in obs["size"]],
                    "pose": obs_pose,
                }
            }
        }
        planner_cfg = MotionPlannerCfg.create(
            robot=robot_cfg_path,
            scene_model=world_cfg,
        )
        self.planner = MotionPlanner(planner_cfg)
        self.planner.warmup(enable_graph=True)

    def _on_joint_state(self, msg: RosJointState) -> None:
        with self.joint_lock:
            self.latest_js = msg

    def _get_latest_q(self, n: int = 6) -> list[float] | None:
        with self.joint_lock:
            if self.latest_js is not None and len(self.latest_js.position) >= n:
                return [float(v) for v in self.latest_js.position[:n]]
        return None

    def wait_for_closed_loop_ready(self, timeout_s: float = 30.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._get_latest_q() is not None and self.get_clock().now().nanoseconds > 0:
                if self.validity_client.wait_for_service(timeout_sec=0.5):
                    return True
            time.sleep(0.1)
        return False

    def publish_markers(self, ee_points: list[list[float]]) -> None:
        arr = MarkerArray()
        frame_id = self.scenario.get("frame_id", "base_link")
        obs = self.scenario["obstacle"]

        pillar = Marker()
        pillar.header.frame_id = frame_id
        pillar.ns = "obstacle"
        pillar.id = 0
        pillar.type = Marker.CUBE
        pillar.action = Marker.ADD
        pillar.pose.position.x = float(obs["position"][0])
        pillar.pose.position.y = float(obs["position"][1])
        pillar.pose.position.z = float(obs["position"][2])
        pillar.pose.orientation.w = 1.0
        pillar.scale.x = float(obs["size"][0])
        pillar.scale.y = float(obs["size"][1])
        pillar.scale.z = float(obs["size"][2])
        pillar.color.r = float(obs["color_rgb"][0])
        pillar.color.g = float(obs["color_rgb"][1])
        pillar.color.b = float(obs["color_rgb"][2])
        pillar.color.a = 0.85
        arr.markers.append(pillar)

        for idx, tgt in enumerate(self.scenario["targets"], start=1):
            m = Marker()
            m.header.frame_id = frame_id
            m.ns = "targets"
            m.id = idx
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(tgt["position"][0])
            m.pose.position.y = float(tgt["position"][1])
            m.pose.position.z = float(tgt["position"][2])
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.064
            m.color.r = float(tgt["color_rgb"][0])
            m.color.g = float(tgt["color_rgb"][1])
            m.color.b = float(tgt["color_rgb"][2])
            m.color.a = 0.95
            arr.markers.append(m)

        if ee_points:
            line = Marker()
            line.header.frame_id = frame_id
            line.ns = "curobo_path"
            line.id = 100
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = 0.012
            line.color.r = 0.1
            line.color.g = 0.85
            line.color.b = 0.95
            line.color.a = 1.0
            for pt in ee_points:
                p = Point()
                p.x, p.y, p.z = float(pt[0]), float(pt[1]), float(pt[2])
                line.points.append(p)
            arr.markers.append(line)

        self.marker_pub.publish(arr)

        co = CollisionObject()
        co.header.frame_id = frame_id
        co.id = obs["name"]
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [float(v) for v in obs["size"]]
        pose = RosPose()
        pose.position.x = float(obs["position"][0])
        pose.position.y = float(obs["position"][1])
        pose.position.z = float(obs["position"][2])
        pose.orientation.w = 1.0
        co.primitives.append(prim)
        co.primitive_poses.append(pose)
        co.operation = CollisionObject.ADD

        ps = PlanningScene()
        ps.is_diff = True
        ps.world.collision_objects.append(co)
        for _ in range(5):
            self.scene_pub.publish(ps)
            time.sleep(0.1)

    def _check_moveit_validity(self, joint_names: list[str], q: list[float]) -> bool | None:
        if not self.validity_client.service_is_ready():
            return None
        req = GetStateValidity.Request()
        req.group_name = "arm"
        rs = RobotState()
        rs.joint_state.name = joint_names
        rs.joint_state.position = [float(v) for v in q]
        req.robot_state = rs
        done = threading.Event()
        holder: dict[str, object] = {}

        def _cb(fut) -> None:
            holder["resp"] = fut.result()
            done.set()

        self.validity_client.call_async(req).add_done_callback(_cb)
        if done.wait(timeout=2.0) and holder.get("resp") is not None:
            return bool(holder["resp"].valid)
        return None

    def _dispatch_trajectory(
        self, joint_names: list[str], points: list[list[float]], dt: float = 0.02
    ) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_names
        for i, q in enumerate(points):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            sec = int((i + 1) * dt)
            nsec = int(((i + 1) * dt - sec) * 1e9)
            pt.time_from_start.sec = sec
            pt.time_from_start.nanosec = nsec
            goal.trajectory.points.append(pt)

        self.traj_pub.publish(goal.trajectory)
        if self.mode != "closed-loop":
            return True

        # Pace smoothly by Isaac Sim /clock sim time onto /joint_command (eliminates wall-clock stutter)
        n_pts = len(points)
        if n_pts == 0:
            return False
        raw_dur = max(0.5, n_pts * dt)
        sim_dur = max(2.2, raw_dur * 2.5)
        t_start = self.get_clock().now().nanoseconds * 1e-9
        while True:
            t_now = self.get_clock().now().nanoseconds * 1e-9
            elapsed = max(0.0, t_now - t_start)
            alpha = min(1.0, elapsed / sim_dur)
            f_idx = alpha * (n_pts - 1)
            i0 = int(f_idx)
            i1 = min(n_pts - 1, i0 + 1)
            frac = f_idx - i0
            q_cmd = [
                points[i0][k] + frac * (points[i1][k] - points[i0][k])
                for k in range(len(joint_names))
            ]
            js_msg = RosJointState()
            js_msg.header.stamp = self.get_clock().now().to_msg()
            js_msg.name = joint_names
            js_msg.position = q_cmd
            self.cmd_pub.publish(js_msg)
            if alpha >= 1.0:
                break
            time.sleep(0.015)

        # Wait for /joint_states convergence (max |q_actual - q_goal| < 0.015 rad)
        q_goal = points[-1]
        settle_t0 = self.get_clock().now().nanoseconds * 1e-9
        while (self.get_clock().now().nanoseconds * 1e-9 - settle_t0) < 4.0:
            js_msg = RosJointState()
            js_msg.header.stamp = self.get_clock().now().to_msg()
            js_msg.name = joint_names
            js_msg.position = [float(v) for v in q_goal]
            self.cmd_pub.publish(js_msg)
            q_act = self._get_latest_q(len(joint_names))
            if q_act is not None:
                if max(abs(a - b) for a, b in zip(q_act, q_goal)) < 0.015:
                    break
            time.sleep(0.015)
        return True

    def run_demo(self) -> dict:
        device_cfg = DeviceCfg()
        joint_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
        metrics: dict = {"mode": self.mode, "phases": {}, "naive_vs_curobo": {}}

        if self.mode == "closed-loop":
            ready = self.wait_for_closed_loop_ready(timeout_s=30.0)
            metrics["closed_loop_ready"] = ready
            if not ready:
                self.get_logger().error("Timed out waiting for /joint_states or FollowJointTrajectory")
                return metrics

        Path(PHASE_MARKER_FILE).write_text("home\n", encoding="utf-8")
        Path(RECORD_STATE_FILE).write_text("recording\n", encoding="utf-8")
        time.sleep(0.6)
        current_q = self._get_latest_q(6) or [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        all_ee_pts: list[list[float]] = []
        target2_traj: list[list[float]] = []
        for idx, tgt in enumerate(self.scenario["targets"]):
            t0 = time.monotonic()
            start_state = JointState.from_position(
                device_cfg.to_device([current_q]), joint_names=joint_names
            )
            seed_q = JointState.from_position(
                device_cfg.to_device([[float(v) for v in tgt["seed_q"]]]),
                joint_names=joint_names,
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
                    pos_tensor = plan_js.position.reshape(-1, len(joint_names)).detach().cpu()
                    last_tstep = getattr(result, "interpolated_last_tstep", None)
                    if last_tstep is not None and not hasattr(result, "get_interpolated_plan"):
                        try:
                            n_valid = int(last_tstep.item() if hasattr(last_tstep, "item") else last_tstep)
                            if n_valid > 0:
                                pos_tensor = pos_tensor[:n_valid]
                        except Exception:
                            pass
                    traj_pts = pos_tensor.tolist()
                    if idx == 1:
                        target2_traj = list(traj_pts)
                    for q in traj_pts[::3]:
                        qs = JointState.from_position(device_cfg.to_device([q]), joint_names=joint_names)
                        ko = self.planner.ik_solver.kinematics.compute_kinematics(qs)
                        p = ko.tool_poses.get_link_pose("ee_link").position.reshape(-1).detach().cpu().tolist()
                        all_ee_pts.append([float(p[0]), float(p[1]), float(p[2])])
                    self._dispatch_trajectory(joint_names, traj_pts, dt=dt)
                    current_q = traj_pts[-1]

            time.sleep(0.5)
            Path(PHASE_MARKER_FILE).write_text(f"{tgt['phase']}\n", encoding="utf-8")
            time.sleep(0.6)
            q_actual = self._get_latest_q(len(joint_names)) or current_q
            max_q_err = round(max(abs(a - b) for a, b in zip(q_actual, current_q)), 5)
            ee_actual = None
            ee_err_cm = None
            try:
                tf = self.tf_buffer.lookup_transform("base_link", "ee_link", rclpy.time.Time())
                t = tf.transform.translation
                ee_actual = [round(t.x, 4), round(t.y, 4), round(t.z, 4)]
                tgt_pos = [float(v) for v in tgt["position"]]
                ee_err_cm = round(
                    sum((a - b) ** 2 for a, b in zip([t.x, t.y, t.z], tgt_pos)) ** 0.5 * 100.0, 3
                )
            except Exception:
                pass

            metrics["phases"][tgt["name"]] = {
                "success": success,
                "plan_ms": plan_ms,
                "waypoints": len(traj_pts),
                "max_q_error_rad": max_q_err,
                "ee_error_cm": ee_err_cm,
                "ee_actual_tf": ee_actual,
            }

        # Return to home pose at end of closed-loop cycle
        home_start = JointState.from_position(device_cfg.to_device([current_q]), joint_names=joint_names)
        home_q = JointState.from_position(device_cfg.to_device([[0.0] * 6]), joint_names=joint_names)
        home_ee = self.planner.ik_solver.kinematics.compute_kinematics(home_q).tool_poses.get_link_pose("ee_link")
        home_res = self.planner.plan_pose(GoalToolPose.from_poses({"ee_link": home_ee}), home_start)
        if bool(home_res is not None and home_res.success.item()):
            home_js = home_res.get_interpolated_plan() if hasattr(home_res, "get_interpolated_plan") else None
            if home_js is not None:
                home_pts = home_js.position.reshape(-1, len(joint_names)).detach().cpu().tolist()
                if home_pts:
                    self._dispatch_trajectory(joint_names, home_pts, dt=0.02)
        Path(RECORD_STATE_FILE).write_text("done\n", encoding="utf-8")

        self.publish_markers(all_ee_pts)

        # Naive linear (21 samples Target1_Red -> Target2_Green) vs cuRobo collision check
        q1 = [float(v) for v in self.scenario["targets"][0]["seed_q"]]
        q2 = [float(v) for v in self.scenario["targets"][1]["seed_q"]]
        naive_moveit_collisions = 0
        for i in range(21):
            alpha = i / 20.0
            q_interp = [(1.0 - alpha) * a + alpha * b for a, b in zip(q1, q2)]
            valid = self._check_moveit_validity(joint_names, q_interp)
            if valid is False:
                naive_moveit_collisions += 1
        curobo_invalid = 0
        for q_pt in target2_traj:
            if self._check_moveit_validity(joint_names, q_pt) is False:
                curobo_invalid += 1
        metrics["naive_vs_curobo"] = {
            "naive_linear_samples": 21,
            "naive_linear_invalid_states": naive_moveit_collisions,
            "curobo_waypoints_checked": len(target2_traj),
            "curobo_invalid_states": curobo_invalid,
            "curobo_target2_success": metrics["phases"].get("Target2_Green", {}).get("success", False),
        }
        return metrics


def run_advanced_probe(robot_cfg_path: str, scenario: dict) -> dict:
    """Probe real cuRobo v2 GPU APIs: TrajectoryTimeOpt, ModelPredictiveControl, and Mapper."""
    probe: dict = {}

    # 1. curobo.trajectory_timeopt (TrajectoryTimeOpt, TrajectoryTimeOptCfg)
    try:
        from curobo.trajectory_timeopt import TrajectoryTimeOpt, TrajectoryTimeOptCfg
        probe["trajectory_timeopt"] = {
            "available": True,
            "TrajectoryTimeOpt": TrajectoryTimeOpt.__name__,
            "TrajectoryTimeOptCfg": TrajectoryTimeOptCfg.__name__,
        }
    except Exception as exc:
        probe["trajectory_timeopt"] = {"available": False, "error": str(exc)}

    # 2. curobo.model_predictive_control (ModelPredictiveControlCfg.create + ModelPredictiveControl + step latency)
    try:
        from curobo.model_predictive_control import ModelPredictiveControl, ModelPredictiveControlCfg

        world_cfg = {
            "cuboid": {
                "table": {"dims": [1.2, 1.2, 0.04], "pose": [0.0, 0.0, -0.02, 1.0, 0.0, 0.0, 0.0]},
                "pillar": scenario.get("pillar", {"dims": [0.12, 0.12, 0.6], "pose": [0.35, 0.0, 0.3, 1.0, 0.0, 0.0, 0.0]}),
            }
        }
        mpc_cfg = ModelPredictiveControlCfg.create(robot=robot_cfg_path, scene_model=world_cfg)
        mpc = ModelPredictiveControl(mpc_cfg)
        device_cfg = DeviceCfg()
        joint_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
        q0 = JointState.from_position(
            device_cfg.to_device([[0.0, -0.5, 1.0, 0.0, 0.5, 0.0]]),
            joint_names=joint_names,
        )
        t0 = time.monotonic()
        if hasattr(mpc, "optimize_action_sequence"):
            mpc.optimize_action_sequence(q0)
        elif hasattr(mpc, "step"):
            mpc.step(q0)
        step_ms = round((time.monotonic() - t0) * 1000.0, 2)
        probe["model_predictive_control"] = {
            "available": True,
            "instantiated": True,
            "step_latency_ms": step_ms,
        }
    except Exception as exc:
        probe["model_predictive_control"] = {"available": False, "error": str(exc)}

    # 3. curobo.perception (Mapper, MapperCfg GPU instantiation)
    try:
        from curobo.perception import Mapper, MapperCfg

        mapper_cfg = MapperCfg()
        mapper = Mapper(mapper_cfg)
        probe["perception_mapper"] = {
            "available": True,
            "instantiated": mapper is not None,
        }
    except Exception as exc:
        probe["perception_mapper"] = {"available": False, "error": str(exc)}

    Path(PROBE_OUT).parent.mkdir(parents=True, exist_ok=True)
    Path(PROBE_OUT).write_text(json.dumps(probe, indent=2), encoding="utf-8")
    return probe


def main() -> int:
    parser = argparse.ArgumentParser(description="cuRobo v2 ROS 2 E2E demo")
    parser.add_argument("--robot-cfg", default="/tmp/curobo_e2e/custom_arm_curobo.yml")
    parser.add_argument("--scenario", default=DEFAULT_SCENARIO)
    parser.add_argument("--mode", choices=["closed-loop", "plan-only"], default="closed-loop")
    parser.add_argument("--probe-advanced", action="store_true")
    args = parser.parse_args()

    scenario = yaml.safe_load(Path(args.scenario).read_text(encoding="utf-8"))
    if args.probe_advanced:
        probe = run_advanced_probe(args.robot_cfg, scenario)
        print(json.dumps({"advanced_probe": probe}, indent=2))
    rclpy.init()
    node = CuroboRos2Demo(args.robot_cfg, scenario, args.mode)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        metrics = node.run_demo()
        Path(METRICS_OUT).parent.mkdir(parents=True, exist_ok=True)
        Path(METRICS_OUT).write_text(json.dumps(metrics, indent=2), encoding="utf-8")
        print(json.dumps(metrics, indent=2))
        ok = all(p.get("success", False) for p in metrics.get("phases", {}).values())
        return 0 if ok else 1
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
