#!/usr/bin/env python3
"""Task 1: send one NavigateToPose goal in map frame and record the outcome."""
from __future__ import annotations

import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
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


class SingleGoalNode(Node):
    def __init__(self):
        super().__init__(
            "nav_mission_single_goal",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.declare_parameter("goal_x", 0.0)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("goal_yaw", 0.0)
        self.declare_parameter("config_file", "")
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
    argv, cli = extract_plain_options(raw_argv, ["--output", "--config"])
    rclpy.init(args=[sys.argv[0]] + argv)
    node = None
    root = package_root()
    try:
        node = SingleGoalNode()
        cfg_path = resolve_path(
            cli.get("--config") or node.get_parameter("config_file").value or "config/task_config.yaml",
            root,
        )
        cfg = load_yaml(cfg_path)
        output_path = resolve_path(
            cli.get("--output") or node.get_parameter("output").value or "results/task1_before.json",
            root,
        )

        frame = str(cfg.get("goal_frame", "map"))
        base_frame = str(cfg.get("base_frame", "base_footprint"))
        xy_tol = float(cfg["xy_goal_tolerance"])
        yaw_tol = float(cfg["yaw_goal_tolerance"])
        timeout_sec = float(cfg["single_goal_timeout"])
        initial_pose_wait = float(cfg.get("initial_pose_wait_timeout", 15.0))
        goal_x = float(node.get_parameter("goal_x").value)
        goal_y = float(node.get_parameter("goal_y").value)
        goal_yaw_input = float(node.get_parameter("goal_yaw").value)
        goal_yaw = normalize_angle(goal_yaw_input)
        qx, qy, qz, qw = yaw_to_quaternion(goal_yaw)

        result = {
            "task": "task1_single_goal",
            "started_at": now_iso(),
            "finished_at": None,
            "map": cfg.get("map"),
            "goal_frame": frame,
            "base_frame": base_frame,
            "action": cfg.get("navigate_action"),
            "goal": {
                "frame_id": frame,
                "x": goal_x,
                "y": goal_y,
                "yaw": goal_yaw,
                "yaw_input": goal_yaw_input,
                "quaternion": {"x": qx, "y": qy, "z": qz, "w": qw},
            },
            "tolerance": {
                "xy_goal_tolerance_m": xy_tol,
                "yaw_goal_tolerance_rad": yaw_tol,
            },
            "single_goal_timeout_sec": timeout_sec,
            "config_file": str(cfg_path),
            "initial_pose": None,
            "actual_stop_pose": None,
            "position_error_m": None,
            "yaw_error_rad": None,
            "yaw_error_deg": None,
            "within_tolerance": False,
            "action_result": "error",
            "action_status_code": None,
            "overall_result": "failed",
            "timed_out": False,
            "goal_canceled": False,
            "elapsed_sec": 0.0,
            "error": None,
        }
        tf_cache = TfPoseCache(node, cfg["tf_topic"], cfg["tf_static_topic"])
        client = ActionClient(node, NavigateToPose, cfg["navigate_action"])
        cmd_pub = node.create_publisher(Twist, cfg["cmd_vel_topic"], 10)

        result["initial_pose"] = None
        try:
            result["initial_pose"] = tf_cache.lookup_pose(
                frame, base_frame, timeout_sec=initial_pose_wait
            )
        except Exception as exc:  # noqa: BLE001
            result["initial_pose_error"] = str(exc)

        if not wait_for_action_server(client, node, 30.0):
            raise RuntimeError(f"action server not available: {cfg['navigate_action']}")

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = frame
        goal_msg.pose.header.stamp = node.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = goal_x
        goal_msg.pose.pose.position.y = goal_y
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.x = qx
        goal_msg.pose.pose.orientation.y = qy
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        feedback_state = {"last_log": 0.0, "distance": None, "recoveries": None}

        def feedback_cb(feedback_msg) -> None:
            feedback = feedback_msg.feedback
            distance = getattr(feedback, "distance_remaining", None)
            recoveries = getattr(feedback, "number_of_recoveries", None)
            feedback_state["distance"] = None if distance is None else float(distance)
            feedback_state["recoveries"] = recoveries
            current = time.monotonic()
            if current - feedback_state["last_log"] >= 5.0:
                feedback_state["last_log"] = current
                node.get_logger().info(
                    f"navigating: distance_remaining={feedback_state['distance']} "
                    f"recoveries={recoveries}"
                )

        node.get_logger().info(
            f"sending goal frame={frame} x={goal_x:.3f} y={goal_y:.3f} yaw={goal_yaw:.3f}"
        )
        action_start = time.monotonic()
        result["started_at"] = now_iso()
        send_future = client.send_goal_async(goal_msg, feedback_callback=feedback_cb)
        goal_handle = None
        result_future = None
        timed_out = False
        interrupted = False

        if not spin_until_future_complete(node, send_future, 10.0):
            result["action_result"] = "timeout"
            result["error"] = "timed out waiting for goal acceptance"
            result["timed_out"] = True
            publish_zero_velocity(node, cmd_pub, 1.0)
        else:
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                result["action_result"] = "failed"
                result["error"] = "goal rejected by NavigateToPose server"
                publish_zero_velocity(node, cmd_pub, 1.0)
            else:
                result_future = goal_handle.get_result_async()
                try:
                    while not result_future.done():
                        rclpy.spin_once(node, timeout_sec=0.1)
                        if time.monotonic() - action_start > timeout_sec:
                            timed_out = True
                            node.get_logger().error(
                                f"goal timeout after {timeout_sec:.1f}s; canceling and stopping"
                            )
                            result["timed_out"] = True
                            result["goal_canceled"] = True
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

        action_finish_wall = time.monotonic()
        elapsed = action_finish_wall - action_start

        result["feedback"] = {
            "distance_remaining_m": feedback_state["distance"],
            "number_of_recoveries": feedback_state["recoveries"],
        }

        if interrupted:
            result["action_result"] = "canceled"
            result["error"] = "interrupted by user"
        elif timed_out:
            result["action_result"] = "timeout"
            result["error"] = f"goal did not finish within {timeout_sec:.1f}s"
        elif result_future is not None and result_future.done():
            try:
                response = result_future.result()
                status_code = int(response.status)
                result["action_status_code"] = status_code
                result["action_result"] = STATUS_NAMES.get(status_code, f"status_{status_code}")
            except Exception as exc:  # noqa: BLE001
                result["action_result"] = "error"
                result["error"] = f"failed to read action result: {exc}"
        elif result["action_result"] == "error":
            result["error"] = "no action result available"

        if result["action_result"] in ("failed", "canceled") and not result["timed_out"]:
            publish_zero_velocity(node, cmd_pub, 1.0)

        actual = None
        try:
            actual = tf_cache.lookup_pose(
                frame, base_frame, timeout_sec=15.0, fresh_after=action_finish_wall
            )
        except Exception as exc:  # noqa: BLE001
            result["pose_error"] = str(exc)

        result["actual_stop_pose"] = actual
        result["elapsed_sec"] = round(elapsed, 3)
        if actual is not None:
            pos_err = math.hypot(actual["x"] - goal_x, actual["y"] - goal_y)
            yaw_err = yaw_error(actual["yaw"], goal_yaw)
            within = pos_err <= xy_tol and yaw_err <= yaw_tol
            result["position_error_m"] = round(pos_err, 6)
            result["yaw_error_rad"] = round(yaw_err, 6)
            result["yaw_error_deg"] = round(math.degrees(yaw_err), 4)
            result["within_tolerance"] = bool(within)
        else:
            within = False

        success = result["action_result"] == "success" and within
        result["overall_result"] = "success" if success else "failed"
        result["finished_at"] = now_iso()
        write_json(output_path, result)

        node.get_logger().info(
            f"action_result={result['action_result']} position_error_m="
            f"{result['position_error_m']} yaw_error_rad={result['yaw_error_rad']} "
            f"overall_result={result['overall_result']} output={output_path}"
        )
        return 0 if success else 2
    except Exception as exc:  # noqa: BLE001
        if node is not None:
            node.get_logger().error(f"single_goal failed: {exc}")
        else:
            print(f"single_goal failed before node creation: {exc}", file=sys.stderr)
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
