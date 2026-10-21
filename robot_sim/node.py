#!/usr/bin/env python3
"""ROS 2 (Jazzy) robot simulator node with the MQTT client embedded in-process.

Parameters: robot_name, map_file, init_x, init_y, mqtt_host, mqtt_port,
state_file (restart checkpoint: resumes pose + running program).
ROS topics (ecosystem compliance / inspection): ~/pose (PoseStamped),
~/status (String, full VDA5050 state JSON) at 10 Hz.
VDA5050-style RPC transport runs on MQTT: uagv/<name>/program in,
uagv/<name>/state out.
"""
from __future__ import annotations

import math
import re
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

sys.path.insert(0, "/app")
from robot_sim.runtime import RobotRuntime  # noqa: E402

TICK = 1.0 / 30.0


class RobotNode(Node):
    def __init__(self):
        super().__init__("robot_sim")
        self.declare_parameter("robot_name", "robot-1")
        self.declare_parameter("map_file", "/app/map/normal.json")
        self.declare_parameter("init_x", 1.0)
        self.declare_parameter("init_y", 1.0)
        self.declare_parameter("mqtt_host", "mosquitto")
        self.declare_parameter("mqtt_port", 1883)
        self.declare_parameter("state_file", "/tmp/j_okey_state.json")

        name = self.get_parameter("robot_name").value
        self.runtime = RobotRuntime(
            serial=name,
            map_file=self.get_parameter("map_file").value,
            init_x=float(self.get_parameter("init_x").value),
            init_y=float(self.get_parameter("init_y").value),
            mqtt_host=self.get_parameter("mqtt_host").value,
            mqtt_port=int(self.get_parameter("mqtt_port").value),
            state_file=self.get_parameter("state_file").value,
        )

        topic_ns = "/" + re.sub(r"[^a-zA-Z0-9_]", "_", name)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_pose = self.create_publisher(PoseStamped, f"{topic_ns}/pose", qos)
        self.pub_status = self.create_publisher(String, f"{topic_ns}/status", qos)
        self.create_timer(TICK, self.step)
        self.create_timer(0.1, self.publish_ros)

        self.runtime.start()
        self.get_logger().info(
            f"robot '{name}' online at ({self.runtime.body.x:.2f}, {self.runtime.body.y:.2f})"
            f" mqtt={self.get_parameter('mqtt_host').value}")

    def step(self) -> None:
        self.runtime.tick(TICK)

    def publish_ros(self) -> None:
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "map"
        pose.pose.position.x = self.runtime.body.x
        pose.pose.position.y = self.runtime.body.y
        pose.pose.orientation.z = math.sin(self.runtime.body.heading / 2)
        pose.pose.orientation.w = math.cos(self.runtime.body.heading / 2)
        self.pub_pose.publish(pose)
        self.pub_status.publish(String(data=self.runtime.status_json()))


def main() -> None:
    rclpy.init()
    node = RobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.runtime.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
