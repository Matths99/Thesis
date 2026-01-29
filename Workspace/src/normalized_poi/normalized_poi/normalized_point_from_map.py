#!/usr/bin/env python3
import math
from typing import List, Tuple, Optional

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker


class NormalizedPOIAxesPublisher(Node):
    """
    - Subscribes to consolidated POIs (NOT the raw /yolo_pose stream)
    - Keeps an internal POI list (deduplicated by radius)
    - Publishes stable markers (3 arrows per POI) with stable IDs
    """

    def __init__(self):
        super().__init__("normalized_poi_axes_publisher")

        # Parameters
        self.declare_parameter("topic_poi_pose", "/mission_manager/poi_pose")
        self.declare_parameter("marker_topic", "poi_marker")
        self.declare_parameter("dedup_radius_m", 1.75)
        self.declare_parameter("use_z", False)
        self.declare_parameter("axis_len", 0.75)
        self.declare_parameter("axis_ns", "poi_axes")

        topic_poi_pose = self.get_parameter("topic_poi_pose").value
        marker_topic = self.get_parameter("marker_topic").value

        # Memory
        self._pois: List[Tuple[float, float, float]] = []

        # Sub / Pub
        self.create_subscription(PoseStamped, topic_poi_pose, self._cb_poi, 10)
        self.marker_pub = self.create_publisher(Marker, marker_topic, 10)

        self.get_logger().info(
            f"NormalizedPOIAxesPublisher READY. Sub={topic_poi_pose} Pub={marker_topic}"
        )

    def _nearest_poi(self, xyz: Tuple[float, float, float]) -> Tuple[Optional[int], float]:
        if not self._pois:
            return None, float("inf")

        use_z = bool(self.get_parameter("use_z").value)
        x, y, z = xyz

        best_i = None
        best_d = float("inf")
        for i, (px, py, pz) in enumerate(self._pois):
            dx = x - px
            dy = y - py
            dz = (z - pz) if use_z else 0.0
            d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if d < best_d:
                best_d = d
                best_i = i

        return best_i, best_d

    def _cb_poi(self, msg: PoseStamped):
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        z = float(msg.pose.position.z)
        xyz = (x, y, z)

        radius = float(self.get_parameter("dedup_radius_m").value)
        idx, dist = self._nearest_poi(xyz)

        if idx is not None and dist < radius:
            self._pois[idx] = xyz
            self.get_logger().info(f"[POI-NORM] updated idx={idx} dist={dist:.2f} xyz={xyz}")
        else:
            self._pois.append(xyz)
            self.get_logger().info(f"[POI-NORM] added idx={len(self._pois)-1} xyz={xyz} total={len(self._pois)}")

        self._publish_all_markers(frame_id=msg.header.frame_id if msg.header.frame_id else "map")

    def _publish_all_markers(self, frame_id: str):
        axis_len = float(self.get_parameter("axis_len").value)
        ns = str(self.get_parameter("axis_ns").value)

        # 3 arrows per POI with stable IDs:
        # base_id = i*3, then +0,+1,+2
        for i, (x, y, z) in enumerate(self._pois):
            base_id = i * 3
            self._publish_arrow(ns, base_id + 0, frame_id, x, y, z, axis_len, (1.0, 0.0, 0.0))  # X
            self._publish_arrow(ns, base_id + 1, frame_id, x, y, z, axis_len, (0.0, 1.0, 0.0))  # Y
            self._publish_arrow(ns, base_id + 2, frame_id, x, y, z, axis_len, (0.0, 0.0, 1.0))  # Z

    def _publish_arrow(
        self,
        ns: str,
        marker_id: int,
        frame_id: str,
        x: float,
        y: float,
        z: float,
        axis_len: float,
        color_rgb: Tuple[float, float, float],
    ):
        # unit vectors
        if marker_id % 3 == 0:
            vx, vy, vz = 1.0, 0.0, 0.0
        elif marker_id % 3 == 1:
            vx, vy, vz = 0.0, 1.0, 0.0
        else:
            vx, vy, vz = 0.0, 0.0, 1.0

        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = ns
        marker.id = int(marker_id)
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        start = Point(x=x, y=y, z=z)
        end = Point(x=x + axis_len * vx, y=y + axis_len * vy, z=z + axis_len * vz)
        marker.points = [start, end]

        marker.scale.x = 0.03  # shaft
        marker.scale.y = 0.06  # head
        marker.scale.z = 0.10

        marker.color.r = float(color_rgb[0])
        marker.color.g = float(color_rgb[1])
        marker.color.b = float(color_rgb[2])
        marker.color.a = 1.0

        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0

        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = NormalizedPOIAxesPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
