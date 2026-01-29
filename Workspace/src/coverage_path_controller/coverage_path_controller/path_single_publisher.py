#!/usr/bin/env python3
import json
import math
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


# ---------------------------
# QUI: funzione senza dipendenze
# ---------------------------
def yaw_to_quaternion(yaw: float):
    """
    Converte un angolo yaw in quaternion (x, y, z, w)
    """
    qx = 0.0
    qy = 0.0
    qz = math.sin(yaw / 2.0)
    qw = math.cos(yaw / 2.0)
    return qx, qy, qz, qw


# ---------------------------
# Classe del publisher
# ---------------------------
class OneShotPathPublisher(Node):

    def __init__(self):
        super().__init__('one_shot_path_publisher')

        self.declare_parameter('json_path_file', '/home/matths/Desktop/coverageplannerTOT/coverageplanner2/output/mission_path_smoothed_voronoi.json')
        # self.declare_parameter('json_path_file', '/home/matths/Desktop/coverageplannerTOT/coverageplanner2/output/mission_path_grid_smoothed.json')
        # self.declare_parameter('json_path_file', '/home/matths/Desktop/coverageplannerTOT/coverageplanner/output/mission_path_smoothed.json')
        self.declare_parameter('path_topic', '/mission_path')
        self.declare_parameter('frame_id', 'map')

        json_file = self.get_parameter('json_path_file').value
        topic = self.get_parameter('path_topic').value
        frame = self.get_parameter('frame_id').value

        pub = self.create_publisher(Path, topic, 10)

        # Load JSON
        with open(json_file, 'r') as f:
            data = json.load(f)

        path_msg = Path()
        path_msg.header.frame_id = frame

        for p in data["path"]:
            pose = PoseStamped()
            pose.header.frame_id = frame

            pose.pose.position.x = float(p["x"])
            pose.pose.position.y = float(p["y"])
            pose.pose.position.z = 0.0

            yaw = float(p["theta"])
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw

            path_msg.poses.append(pose)

        self.get_logger().info(f"Publishing path with {len(path_msg.poses)} points.")

        # Publish once
        path_msg.header.stamp = self.get_clock().now().to_msg()
        pub.publish(path_msg)

        # Exit
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    OneShotPathPublisher()




