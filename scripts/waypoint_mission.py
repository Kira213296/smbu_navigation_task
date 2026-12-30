#!/usr/bin/env python3
"""Task 3: execute a waypoint list with Nav2's FollowWaypoints action."""
from __future__ import annotations

import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

from nav_utils import (
    TfPoseCache,
    extract_plain_options,
    load_yaml,
    normalize_angle,
    now_iso,
    package_root,
    publish_zero_velocity,
    resolve_path,
    spin_until_future_complete,
    wait_for_action_server,
    write_json,
    yaw_error,
    yaw_to_quaternion,
)

STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "unknown",
    GoalStatus.STATUS_ACCEPTED: "accepted",
    GoalStatus.STATUS_EXECUTING: "executing",
    GoalStatus.STATUS_CANCELING: "canceling",
    GoalStatus.STATUS_SUCCEEDED: "success",
    GoalStatus.STATUS_CANCELED: "canceled",
    GoalStatus.STATUS_ABORTED: "failed",
}


class WaypointMissionNode(Node):
    def __init__(self):
        super().__init__(
            "nav_mission_waypoint_mission",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.declare_parameter("config_file", "")
        self.declare_parameter("waypoints_file", "")
        self.declare_parameter("output", "")


def cancel_goal(node, goal_handle) -> None:
    if goal_handle is None:
        return
    try:
        future = goal_handle.cancel_goal_async()
        spin_until_future_complete(node, future, 3.0)
    except Exception as exc:  # noqa: BLE001
        node.get_logger().warning(f"cancel_goal_async failed: {exc}")


def main() -> int:
    raw_argv = sys.argv[1:]
    argv, cli = extract_plain_options(
        raw_argv, ["--output", "--params-file", "--waypoints", "--config"]
    )
    rclpy.init(args=[sys.argv[0]] + argv)
    node = None
    root = package_root()
    try:
        node = WaypointMissionNode()
        cfg_path = resolve_path(
            cli.get("--config") or node.get_parameter("config_file").value or "config/task_config.yaml",
            root,
        )
        cfg = load_yaml(cfg_path)
        waypoints_path = resolve_path(
            cli.get("--params-file")
            or cli.get("--waypoints")
            or node.get_parameter("waypoints_file").value
            or "config/waypoints.yaml",
            root,
        )
        wp_cfg = load_yaml(waypoints_path)
        output_path = resolve_path(
            cli.get("--output") or node.get_parameter("output").value or "results/task3_waypoints.json",
            root,
        )

        frame = str(wp_cfg.get("frame_id") or cfg.get("goal_frame", "map"))
        base_frame = str(cfg.get("base_frame", "base_footprint"))
        xy_tol = float(cfg["xy_goal_tolerance"])
        yaw_tol = float(cfg["yaw_goal_tolerance"])
        timeout_sec = float(cfg["single_goal_timeout"])
        initial_pose_wait = float(cfg.get("initial_pose_wait_timeout", 15.0))
        raw_waypoints = wp_cfg.get("waypoints") or []
        if not isinstance(raw_waypoints, list) or not raw_waypoints:
            raise ValueError(f"no waypoints found in {waypoints_path}")

        goals = []
        for i, item in enumerate(raw_waypoints):
            if not isinstance(item, dict) or "x" not in item or "y" not in item:
                raise ValueError(f"invalid waypoint #{i}: {item!r}")
            x = float(item["x"])
            y = float(item["y"])
            yaw = normalize_angle(float(item.get("yaw", 0.0)))
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            pose = PoseStamped()
            pose.header.frame_id = frame
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            goals.append(
                {
                    "index": i,
                    "x": x,
                    "y": y,
                    "yaw": yaw,
                    "quaternion": {"x": qx, "y": qy, "z": qz, "w": qw},
                    "pose": pose,
                }
            )

        result = {
            "task": "task3_waypoint_mission",
            "started_at": now_iso(),
            "finished_at": None,
            "map": cfg.get("map"),
            "goal_frame": frame,
            "base_frame": base_frame,
            "action": cfg.get("follow_waypoints_action"),
            "waypoints_config": str(waypoints_path),
            "config_file": str(cfg_path),
            "waypoint_count": len(goals),
            "stop_on_failure_expected": True,
            "single_goal_timeout_sec": timeout_sec,
            "tolerance": {
                "xy_goal_tolerance_m": xy_tol,
                "yaw_goal_tolerance_rad": yaw_tol,
            },
            "action_result": "error",
            "action_status_code": None,
            "overall_result": "failed",
            "missed_waypoints": [],
            "timed_out": False,
            "timeout_index": None,
            "goal_canceled": False,
            "total_elapsed_sec": 0.0,
            "initial_pose": None,
            "feedback": {"count": 0, "last_current_waypoint": None},
            "waypoints": [
                {
                    "index": g["index"],
                    "target": {
                        "frame_id": frame,
                        "x": g["x"],
                        "y": g["y"],
                        "yaw": g["yaw"],
                        "quaternion": g["quaternion"],
                    },
                    "status": "not_executed",
                    "actual_stop_pose": None,
                    "position_error_m": None,
                    "yaw_error_rad": None,
                    "yaw_error_deg": None,
                    "within_tolerance": False,
                    "elapsed_sec": None,
                    "error": None,
                }
                for g in goals
            ],
            "error": None,
        }

        tf_cache = TfPoseCache(node, cfg["tf_topic"], cfg["tf_static_topic"])
        cmd_pub = node.create_publisher(Twist, cfg["cmd_vel_topic"], 10)
        try:
            result["initial_pose"] = tf_cache.lookup_pose(
                frame, base_frame, timeout_sec=initial_pose_wait
            )
        except Exception as exc:  # noqa: BLE001
            result["initial_pose_error"] = str(exc)

        client = ActionClient(node, FollowWaypoints, cfg["follow_waypoints_action"])
        if not wait_for_action_server(client, node, 30.0):
            raise RuntimeError(f"action server not available: {cfg['follow_waypoints_action']}")

        goal_msg = FollowWaypoints.Goal()
        goal_msg.poses = [g["pose"] for g in goals]

        n = len(goals)
        active_index = 0
        started_wall = {0: time.monotonic()}
        completed_wall = {}
        sampled_poses = {}
        best_pose_by_index = {}
        best_error_by_index = {}
        feedback_state = {"count": 0, "last_current_waypoint": None, "last_log": 0.0}
        timeout_index = None
        final_pose = None

        def feedback_cb(feedback_msg) -> None:
            nonlocal active_index
            idx = int(feedback_msg.feedback.current_waypoint)
            now_wall = time.monotonic()
            feedback_state["count"] += 1
            feedback_state["last_current_waypoint"] = idx
            if idx < 0 or idx >= n:
                return
            if idx > active_index:
                for previous in range(active_index, idx):
                    completed_wall.setdefault(previous, now_wall)
                    # FollowWaypoints publishes the next index only after the
                    # previous NavigateToPose has already moved the robot. Use
                    # the closest pose observed during the completed waypoint,
                    # not the pose read when the next goal is already active.
                    if previous in best_pose_by_index:
                        sampled_poses[previous] = best_pose_by_index[previous]
                active_index = idx
                started_wall.setdefault(idx, now_wall)
                node.get_logger().info(f"waypoint {idx} started (previous completed)")
            if now_wall - feedback_state["last_log"] >= 5.0:
                feedback_state["last_log"] = now_wall
                node.get_logger().info(
                    f"FollowWaypoints feedback: current_waypoint={idx} "
                    f"completed={sorted(sampled_poses.keys())}"
                )

        def keep_closest_pose() -> None:
            """Sample at 20 Hz (sim clock) while the active waypoint is served."""
            pose_now = tf_cache.try_pose(frame, base_frame)
            if pose_now is None or active_index >= n:
                return
            target = goals[active_index]
            err = math.hypot(pose_now["x"] - target["x"], pose_now["y"] - target["y"])
            old = best_error_by_index.get(active_index)
            if old is None or err < old:
                best_error_by_index[active_index] = err
                best_pose_by_index[active_index] = pose_now

        pose_timer = node.create_timer(0.05, keep_closest_pose)

        node.get_logger().info(
            f"sending {n} waypoints frame={frame}: "
            + ", ".join(f"({g['x']:.2f},{g['y']:.2f})" for g in goals)
        )
        send_wall = time.monotonic()
        result["started_at"] = now_iso()
        send_future = client.send_goal_async(goal_msg, feedback_callback=feedback_cb)
        goal_handle = None
        result_future = None
        timed_out = False
        interrupted = False

        if not spin_until_future_complete(node, send_future, 10.0):
            result["action_result"] = "timeout"
            result["timed_out"] = True
            result["error"] = "timed out waiting for FollowWaypoints goal acceptance"
            publish_zero_velocity(node, cmd_pub, 1.0)
        else:
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                result["action_result"] = "failed"
                result["error"] = "FollowWaypoints goal rejected by server"
                publish_zero_velocity(node, cmd_pub, 1.0)
            else:
                result_future = goal_handle.get_result_async()
                try:
                    while not result_future.done():
                        rclpy.spin_once(node, timeout_sec=0.1)
                        current_start = started_wall.get(active_index, send_wall)
                        if time.monotonic() - current_start > timeout_sec:
                            timed_out = True
                            timeout_index = active_index
                            result["timed_out"] = True
                            result["timeout_index"] = timeout_index
                            result["goal_canceled"] = True
                            node.get_logger().error(
                                f"waypoint {timeout_index} timeout after {timeout_sec:.1f}s; "
                                "canceling and stopping"
                            )
                            cancel_goal(node, goal_handle)
                            publish_zero_velocity(node, cmd_pub, 1.5)
                            wait_until = time.monotonic() + 3.0
                            while not result_future.done() and time.monotonic() < wait_until:
                                rclpy.spin_once(node, timeout_sec=0.05)
                            break
                except KeyboardInterrupt:
                    interrupted = True
                    result["goal_canceled"] = True
                    cancel_goal(node, goal_handle)
                    publish_zero_velocity(node, cmd_pub, 1.5)

        finish_wall = time.monotonic()
        result["total_elapsed_sec"] = round(finish_wall - send_wall, 3)
        result["feedback"] = {
            "count": feedback_state["count"],
            "last_current_waypoint": feedback_state["last_current_waypoint"],
        }

        status_code = None
        missed = []
        overall_status = "error"
        if interrupted:
            result["action_result"] = "canceled"
            result["error"] = "interrupted by user"
            overall_status = "canceled"
        elif timed_out:
            result["action_result"] = "timeout"
            result["error"] = f"waypoint {timeout_index} exceeded {timeout_sec:.1f}s"
            overall_status = "timeout"
        elif result_future is not None and result_future.done():
            try:
                response = result_future.result()
                status_code = int(response.status)
                result["action_status_code"] = status_code
                overall_status = STATUS_NAMES.get(status_code, f"status_{status_code}")
                result["action_result"] = overall_status
                if response.result is not None:
                    missed = [int(x) for x in getattr(response.result, "missed_waypoints", [])]
            except Exception as exc:  # noqa: BLE001
                result["error"] = f"failed to read FollowWaypoints result: {exc}"
                overall_status = "error"
        elif result["action_result"] == "error":
            result["error"] = "no FollowWaypoints result available"

        result["missed_waypoints"] = missed
        if result["action_result"] == "success" and missed:
            result["action_result"] = "failed"
            overall_status = "failed"
        if result["action_result"] in ("failed", "canceled") and not timed_out:
            publish_zero_velocity(node, cmd_pub, 1.0)

        try:
            final_pose = tf_cache.lookup_pose(
                frame, base_frame, timeout_sec=15.0, fresh_after=finish_wall
            )
        except Exception as exc:  # noqa: BLE001
            result["final_pose_error"] = str(exc)

        failure_indices = set()
        if timed_out and timeout_index is not None:
            failure_indices.add(timeout_index)
        elif result["action_result"] in ("failed", "canceled", "error"):
            failure_indices.update(missed)
            if not failure_indices:
                failure_indices.add(active_index)

        for i in range(n):
            entry = result["waypoints"][i]
            target = goals[i]
            pose = None
            if i < active_index:
                entry["status"] = "success"
                pose = sampled_poses.get(i)
                if i in completed_wall and i in started_wall:
                    entry["elapsed_sec"] = round(completed_wall[i] - started_wall[i], 3)
            elif i == active_index and result["action_result"] == "success":
                entry["status"] = "success"
                if i in started_wall:
                    entry["elapsed_sec"] = round(finish_wall - started_wall[i], 3)
                # Use the closest approach observed during the final waypoint
                # too. The robot may still coast/settle after Nav2's goal
                # checker has already declared success, so the post-action
                # pose can be slightly further away than the arrival pose.
                pose = best_pose_by_index.get(i, final_pose)
            elif i in failure_indices:
                if timed_out and i == timeout_index:
                    entry["status"] = "timeout"
                    entry["error"] = f"exceeded {timeout_sec:.1f}s timeout"
                elif result["action_result"] == "canceled":
                    entry["status"] = "canceled"
                else:
                    entry["status"] = "failed"
                if i in started_wall:
                    entry["elapsed_sec"] = round(finish_wall - started_wall[i], 3)
                pose = final_pose
            elif result["action_result"] == "success" and i > active_index:
                # Defensive fallback; normally feedback reaches the final index.
                entry["status"] = "success_unverified_pose"
                entry["error"] = "no completion feedback observed for this index"
            else:
                entry["status"] = "not_executed"
            entry["actual_stop_pose"] = pose
            if pose is not None:
                pos_err = math.hypot(pose["x"] - target["x"], pose["y"] - target["y"])
                yaw_err = yaw_error(pose["yaw"], target["yaw"])
                entry["position_error_m"] = round(pos_err, 6)
                entry["yaw_error_rad"] = round(yaw_err, 6)
                entry["yaw_error_deg"] = round(math.degrees(yaw_err), 4)
                entry["within_tolerance"] = bool(pos_err <= xy_tol and yaw_err <= yaw_tol)
            elif entry["status"] in ("success", "failed", "timeout", "canceled"):
                entry["error"] = entry.get("error") or "TF pose unavailable"

        all_success = (
            result["action_result"] == "success"
            and not missed
            and all(wp["status"] == "success" for wp in result["waypoints"])
            and all(bool(wp["within_tolerance"]) for wp in result["waypoints"])
        )
        result["overall_result"] = "success" if all_success else "failed"
        result["finished_at"] = now_iso()
        write_json(output_path, result)

        summary = [
            f"#{wp['index']}:{wp['status']}"
            f"(err={wp['position_error_m']},t={wp['elapsed_sec']}s)"
            for wp in result["waypoints"]
        ]
        node.get_logger().info(
            f"action_result={result['action_result']} overall={result['overall_result']} "
            f"output={output_path} " + " ".join(summary)
        )
        return 0 if all_success else 2
    except Exception as exc:  # noqa: BLE001
        if node is not None:
            node.get_logger().error(f"waypoint_mission failed: {exc}")
        else:
            print(f"waypoint_mission failed before node creation: {exc}", file=sys.stderr)
        try:
            if "result" in locals() and "output_path" in locals():
                result["error"] = str(exc)
                result["finished_at"] = now_iso()
                result["overall_result"] = "failed"
                write_json(output_path, result)
        except Exception:  # noqa: BLE001
            pass
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
