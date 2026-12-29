"""Shared helpers for the nav_mission single-goal and waypoint missions."""
from __future__ import annotations

import json
import math
import os
import shutil
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer


def now_iso() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


def package_root() -> Path:
    """Return the source package directory (works with --symlink-install too)."""
    here = Path(__file__).resolve()
    candidates = [here.parent.parent, Path.home() / "nav_ws" / "src" / "nav_mission"]
    for candidate in candidates:
        if (candidate / "config" / "task_config.yaml").is_file():
            return candidate
    raise RuntimeError("nav_mission package root not found")


def load_yaml(path: Path) -> dict:
    with open(path, "r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"YAML root is not a mapping: {path}")
    return data


def resolve_path(value: str, root: Path) -> Path:
    path = Path(os.path.expanduser(str(value)))
    if not path.is_absolute():
        path = root / path
    return path


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """Return (x, y, z, w) for a pure yaw rotation."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_error(actual: float, target: float) -> float:
    return abs(normalize_angle(actual - target))


def transform_to_pose(tf_msg) -> dict:
    q = tf_msg.transform.rotation
    t = tf_msg.transform.translation
    yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
    return {
        "frame_id": tf_msg.header.frame_id,
        "base_frame": tf_msg.child_frame_id,
        "stamp": f"{tf_msg.header.stamp.sec}.{tf_msg.header.stamp.nanosec:09d}",
        "x": float(t.x),
        "y": float(t.y),
        "z": float(t.z),
        "yaw": normalize_angle(yaw),
        "yaw_deg": math.degrees(normalize_angle(yaw)),
        "quaternion": {
            "x": float(q.x),
            "y": float(q.y),
            "z": float(q.z),
            "w": float(q.w),
        },
    }


def mirror_file(path: Path) -> None:
    """Best-effort mirror to the VMware shared folder for easy host-side review."""
    mirror_root = Path(
        os.environ.get("NAV_MISSION_MIRROR_DIR", "/mnt/hgfs/share/nav_logs/nav_mission_results")
    )
    try:
        if mirror_root.parent.exists():
            mirror_root.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, mirror_root / path.name)
    except OSError:
        pass


def write_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp, path)
    mirror_file(path)


def spin_until_future_complete(node, future, timeout_sec: float) -> bool:
    deadline = time.monotonic() + timeout_sec
    while not future.done():
        if time.monotonic() >= deadline:
            return False
        rclpy.spin_once(node, timeout_sec=0.05)
    return True


def wait_for_action_server(client, node, timeout_sec: float) -> bool:
    deadline = time.monotonic() + timeout_sec
    while not client.server_is_ready():
        if time.monotonic() >= deadline:
            return False
        rclpy.spin_once(node, timeout_sec=0.1)
    return True


def publish_zero_velocity(node, publisher, duration_sec: float = 1.0, rate_hz: float = 20.0) -> None:
    """Publish zero Twist repeatedly on the final chassis velocity topic."""
    msg = Twist()
    period = 1.0 / rate_hz
    end = time.monotonic() + duration_sec
    while time.monotonic() < end:
        publisher.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.01)
        time.sleep(period)


class TfPoseCache:
    """Minimal TF listener that explicitly reads the namespaced tf topics."""

    def __init__(self, node, tf_topic: str, tf_static_topic: str):
        self.node = node
        self.buffer = Buffer(node=node)
        self.last_dynamic_wall = 0.0
        self.dynamic_count = 0
        self.static_count = 0
        self.last_static_wall = 0.0

        dynamic_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=100, reliability=ReliabilityPolicy.RELIABLE
        )
        static_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._dynamic_sub = node.create_subscription(
            TFMessage, tf_topic, self._on_dynamic, dynamic_qos
        )
        self._static_sub = node.create_subscription(
            TFMessage, tf_static_topic, self._on_static, static_qos
        )

    def _insert(self, msg, is_static: bool = False) -> None:
        for transform in msg.transforms:
            try:
                if is_static:
                    self.buffer.set_transform_static(transform, "nav_mission")
                else:
                    self.buffer.set_transform(transform, "nav_mission")
            except Exception as exc:  # noqa: BLE001
                self.node.get_logger().debug(f"set_transform failed: {exc}")

    def _on_dynamic(self, msg) -> None:
        self._insert(msg)
        self.last_dynamic_wall = time.monotonic()
        self.dynamic_count += 1

    def _on_static(self, msg) -> None:
        self._insert(msg, is_static=True)
        self.last_static_wall = time.monotonic()
        self.static_count += 1

    def lookup_latest(self, target_frame: str, source_frame: str):
        return self.buffer.lookup_transform(target_frame, source_frame, Time())

    def try_pose(self, target_frame: str, source_frame: str):
        try:
            return transform_to_pose(self.lookup_latest(target_frame, source_frame))
        except Exception:  # noqa: BLE001
            return None

    def lookup_pose(
        self,
        target_frame: str,
        source_frame: str,
        timeout_sec: float = 8.0,
        fresh_after: float | None = None,
    ) -> dict:
        deadline = time.monotonic() + timeout_sec
        last_error = None
        while True:
            if fresh_after is None or self.last_dynamic_wall > fresh_after:
                try:
                    tf_msg = self.lookup_latest(target_frame, source_frame)
                    return transform_to_pose(tf_msg)
                except Exception as exc:  # noqa: BLE001
                    last_error = exc
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f"TF {target_frame}->{source_frame} unavailable after {timeout_sec:.1f}s"
                    + (f": {last_error}" if last_error else "")
                )
            rclpy.spin_once(self.node, timeout_sec=0.1)


def extract_plain_options(argv: list[str], names: list[str]) -> tuple[list[str], dict]:
    """Pull custom --option value pairs out of argv before rclpy parses ROS args."""
    args = list(argv)
    found: dict[str, str] = {}
    i = 0
    while i < len(args):
        token = args[i]
        removed = False
        for name in names:
            if token == name and i + 1 < len(args):
                found[name] = args[i + 1]
                del args[i : i + 2]
                removed = True
                break
            if token.startswith(name + "="):
                found[name] = token.split("=", 1)[1]
                del args[i]
                removed = True
                break
        if not removed:
            i += 1
    return args, found
