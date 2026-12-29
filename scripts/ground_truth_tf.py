#!/usr/bin/env python3
"""VM fallback: expose Gazebo ground-truth odometry as the Nav2 odometry TF.

Publishes:
  * static map -> odom identity (the prebuilt map shares the world origin)
  * dynamic odom -> base_footprint from /red_standard_robot1/chassis_odometry_gt
  * nav_msgs/Odometry on the namespaced `odometry` topic (used by fake_vel_transform)

This avoids the point_lio divergence observed in the very slow VMware/llvmpipe
simulation. It is selected by the upstream launch argument ground_truth:=True.
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny, cosy)


class GroundTruthTf(Node):
    def __init__(self):
        super().__init__("ground_truth_tf")
        self.declare_parameter("ground_truth_topic", "chassis_odometry_gt")
        self.declare_parameter("odom_topic", "odometry")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        # Gazebo world spawn (3.4, 9.5) corresponds to map origin (0, 0).
        # Parameters are offsets ADDED to the raw world pose.
        self.declare_parameter("ground_truth_x_offset", 0.0)
        self.declare_parameter("ground_truth_y_offset", 0.0)

        gt_topic = self.get_parameter("ground_truth_topic").value
        odom_topic = self.get_parameter("odom_topic").value
        self.map_frame = self.get_parameter("map_frame").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.offset_x = float(self.get_parameter("ground_truth_x_offset").value)
        self.offset_y = float(self.get_parameter("ground_truth_y_offset").value)

        self.dynamic_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)

        static = TransformStamped()
        static.header.stamp = self.get_clock().now().to_msg()
        static.header.frame_id = self.map_frame
        static.child_frame_id = self.odom_frame
        static.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform(static)

        gt_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.sub = self.create_subscription(Odometry, gt_topic, self.on_ground_truth, gt_qos)
        self.count = 0
        self.get_logger().info(
            f"Ground-truth TF enabled: {gt_topic} -> {self.odom_frame}->{self.base_frame}; "
            f"static {self.map_frame}->{self.odom_frame} identity; "
            f"world offsets=({self.offset_x:.2f}, {self.offset_y:.2f})"
        )

    def on_ground_truth(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        quat = pose.orientation
        yaw = yaw_from_quaternion(quat.x, quat.y, quat.z, quat.w)
        stamp = self.get_clock().now().to_msg()
        map_x = float(pose.position.x) + self.offset_x
        map_y = float(pose.position.y) + self.offset_y

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = map_x
        tf_msg.transform.translation.y = map_y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = 0.0
        tf_msg.transform.rotation.y = 0.0
        tf_msg.transform.rotation.z = math.sin(yaw / 2.0)
        tf_msg.transform.rotation.w = math.cos(yaw / 2.0)
        self.dynamic_broadcaster.sendTransform(tf_msg)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = map_x
        odom.pose.pose.position.y = map_y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        odom.pose.covariance = list(msg.pose.covariance)
        odom.twist = msg.twist
        self.odom_pub.publish(odom)

        self.count += 1
        if self.count == 1 or self.count % 500 == 0:
            self.get_logger().info(
                f"ground truth pose (#{self.count}): x={map_x:.3f}, "
                f"y={map_y:.3f}, yaw={math.degrees(yaw):.1f} deg"
            )


def main():
    rclpy.init()
    node = GroundTruthTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
