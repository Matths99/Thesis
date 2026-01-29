#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import csv
import os
import math

def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

class PathRecorder(Node):
    def __init__(self):
        super().__init__('path_recorder')

        # Output file
        self.output_file = "/home/matths/Desktop/dati_esperimenti/robot_path.csv"

        # crea directory se mancante
        os.makedirs(os.path.dirname(self.output_file), exist_ok=True)

        # apri file in append
        self.csv_file = open(self.output_file, 'w', newline='')
        self.writer = csv.writer(self.csv_file)

        # header CSV
        self.writer.writerow(["time", "x", "y", "yaw", "vx", "vy", "wz"])
        self.csv_file.flush()

        # sottoscrizione odom
        self.create_subscription(Odometry, "/odom", self.odom_callback, 20)

        self.get_logger().info("PathRecorder FULL PRECISION avviato.")
        self.counter = 0

    def odom_callback(self, msg: Odometry):

        t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = quaternion_to_yaw(msg.pose.pose.orientation)

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        wz = msg.twist.twist.angular.z

        # scrivi riga
        self.writer.writerow([t, x, y, yaw, vx, vy, wz])
        self.csv_file.flush()

        self.counter += 1
        if self.counter % 50 == 0:
            self.get_logger().info(f"LOG {self.counter} samples → x={x:.2f} y={y:.2f} yaw={yaw:.2f}")

    def destroy_node(self):
        self.csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PathRecorder()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
