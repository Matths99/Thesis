#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import Twist


class CmdVelMux(Node):
    def __init__(self):
        super().__init__("cmd_vel_mux")

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.VOLATILE

        # input topics (match i tuoi)
        self.declare_parameter("topic_cmd_stanley", "/controlled_vel_stanley")
        self.declare_parameter("topic_cmd_pbvs", "/controlled_vel_pbvs")
        self.declare_parameter("topic_state", "/mission_manager/state")

        # output topic (bridge ascolta questo)
        self.declare_parameter("topic_cmd_out", "/controlled_vel")

        # safety
        self.declare_parameter("stale_timeout_s", 0.35)
        self.declare_parameter("publish_zero_on_switch", True)

        self.t_stanley = 0.0
        self.t_pbvs = 0.0
        self.stale_timeout_s = float(self.get_parameter("stale_timeout_s").value)
        self.publish_zero_on_switch = bool(self.get_parameter("publish_zero_on_switch").value)

        self.active = "STANLEY"  # default
        self._last_active = self.active

        self.pub_out = self.create_publisher(Twist, self.get_parameter("topic_cmd_out").value, qos)

        self.create_subscription(String, self.get_parameter("topic_state").value, self.cb_state, qos)
        self.create_subscription(Twist, self.get_parameter("topic_cmd_stanley").value, self.cb_stanley, qos)
        self.create_subscription(Twist, self.get_parameter("topic_cmd_pbvs").value, self.cb_pbvs, qos)

        self.timer = self.create_timer(0.05, self.watchdog)  # 20 Hz

        self.get_logger().info(
            "CmdVelMux running: "
            f"stanley={self.get_parameter('topic_cmd_stanley').value} "
            f"pbvs={self.get_parameter('topic_cmd_pbvs').value} "
            f"state={self.get_parameter('topic_state').value} "
            f"out={self.get_parameter('topic_cmd_out').value}"
        )

    def cb_state(self, msg: String):
        s = str(msg.data).strip()
        # Adatta ai tuoi nomi reali di stato:
        # MAIN_PATH => STANLEY, INSPECTION => PBVS
        if s == "INSPECTION":
            self.active = "PBVS"
        else:
            self.active = "STANLEY"

        if self.active != self._last_active:
            if self.publish_zero_on_switch:
                self.pub_out.publish(Twist())
            self._last_active = self.active

    def cb_stanley(self, msg: Twist):
        self.t_stanley = time.time()
        if self.active == "STANLEY":
            self.pub_out.publish(msg)

    def cb_pbvs(self, msg: Twist):
        self.t_pbvs = time.time()
        if self.active == "PBVS":
            self.pub_out.publish(msg)

    def watchdog(self):
        now = time.time()
        if self.active == "STANLEY":
            if (now - self.t_stanley) > self.stale_timeout_s:
                self.pub_out.publish(Twist())
        else:
            if (now - self.t_pbvs) > self.stale_timeout_s:
                self.pub_out.publish(Twist())


def main():
    rclpy.init()
    node = CmdVelMux()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
 
