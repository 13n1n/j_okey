#!/usr/bin/env python3
"""Robot simulator ROS 2 node (Jazzy, rclpy, no colcon needed).

Subscribes:
    ~/cmd_order  (std_msgs/String, JSON {'orderId','orderUpdateId','program':
                  [{'op':'go','dir':'forward','units':1,'node':id} |
                   {'op':'turn','deg':+-90|180} | {'op':'wait','seconds':s}]})
    ~/cmd_action (std_msgs/String, JSON {'action': stop|resume|pauseOrder|resumeOrder|
                                          manualDrive|injectFault|clearFault,
                                         'direction': forward|backward|left|right,
                                         'durationMs': int})
    ~/cmd_vel    (geometry_msgs/Twist, direct manual drive, auto-expires after 1 s)
Publishes:
    ~/pose    (geometry_msgs/PoseStamped) at 10 Hz
    ~/status  (std_msgs/String, full JSON status) at 10 Hz
    ~/events  (std_msgs/String, one JSON message per completed program part,
               plus orderDone/wallStop/returnedToPath) - immediately
"""
from __future__ import annotations

import json
import math
import re
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, Twist

sys.path.insert(0, "/app")
from common.graph import WarehouseGraph
from common.procstats import ProcStatsSampler
from robot_sim.logic import RobotLogic

TICK = 0.05


class RobotNode(Node):
    def __init__(self):
        super().__init__("robot_sim")
        self.declare_parameter("robot_name", "robot-1")
        self.declare_parameter("map_file", "/app/map/normal.json")
        self.declare_parameter("init_x", 1.0)
        self.declare_parameter("init_y", 1.0)
        name = self.get_parameter("robot_name").value
        topic_ns = "/" + re.sub(r"[^a-zA-Z0-9_]", "_", name)  # VDA serials may contain '-'
        graph = WarehouseGraph.load(self.get_parameter("map_file").value)
        self.logic = RobotLogic(
            graph,
            float(self.get_parameter("init_x").value),
            float(self.get_parameter("init_y").value),
        )
        self.cmd_vel_deadline = 0.0
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_pose = self.create_publisher(PoseStamped, f"{topic_ns}/pose", qos)
        self.pub_status = self.create_publisher(String, f"{topic_ns}/status", qos)
        self.pub_events = self.create_publisher(String, f"{topic_ns}/events", qos)
        self.create_subscription(String, f"{topic_ns}/cmd_order", self.on_order, qos)
        self.create_subscription(String, f"{topic_ns}/cmd_action", self.on_action, qos)
        self.create_subscription(Twist, f"{topic_ns}/cmd_vel", self.on_cmd_vel, qos)
        self.create_timer(TICK, self.step)
        self.create_timer(0.1, self.publish_pose)
        self.create_timer(0.1, self.publish_status)  # 10 Hz: smooth GUI source
        self.proc = ProcStatsSampler(1.0)  # .latest lands in status JSON
        self.proc.start()
        self.get_logger().info(f"robot sim '{name}' online at "
                               f"({self.logic.x:.2f}, {self.logic.y:.2f})")

    def on_order(self, msg: String) -> None:
        data = json.loads(msg.data)
        program = data.get("program") or []
        self.logic.set_order(data["orderId"], data.get("orderUpdateId", 0), program)
        self.get_logger().info(f"order {data['orderId']}: {len(program)} parts")

    def on_action(self, msg: String) -> None:
        data = json.loads(msg.data)
        action = data.get("action")
        if action == "stop":
            self.logic.stop()
        elif action == "pauseOrder":
            self.logic.pause_order()
        elif action == "resumeOrder":
            self.logic.resume_order()
        elif action == "resume":
            self.logic.resume()
        elif action == "manualDrive":
            self.logic.manual_drive(data.get("direction", "forward"), data.get("durationMs", 500) / 1000.0)
        elif action == "injectFault":
            self.logic.inject_fault()
            self.get_logger().warning("fault injected: stuck")
        elif action == "clearFault":
            self.logic.clear_fault()
        else:
            self.get_logger().warning(f"unknown action {action}")

    def on_cmd_vel(self, msg: Twist) -> None:
        self.cmd_vel_deadline = self.get_clock().now().nanoseconds + 1_000_000_000
        if msg.angular.z:
            self.logic.manual_drive("left" if msg.angular.z > 0 else "right",
                                    min(abs(msg.angular.z), math.pi / 4) / (math.pi / 4))
        elif msg.linear.x:
            self.logic.manual_drive("forward" if msg.linear.x > 0 else "backward",
                                    min(abs(msg.linear.x), 0.6) / 0.6)

    def step(self) -> None:
        for event in self.logic.tick(TICK):
            self.pub_events.publish(String(data=json.dumps(event)))
            self.get_logger().info(event["type"])

    def publish_pose(self) -> None:
        p = PoseStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = "map"
        p.pose.position.x = self.logic.x
        p.pose.position.y = self.logic.y
        p.pose.orientation.z = math.sin(self.logic.theta / 2)
        p.pose.orientation.w = math.cos(self.logic.theta / 2)
        self.pub_pose.publish(p)

    def publish_status(self) -> None:
        data = self.logic.status()
        if self.proc.latest:
            data["proc"] = self.proc.latest
        self.pub_status.publish(String(data=json.dumps(data)))


def main() -> None:
    rclpy.init()
    node = RobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
