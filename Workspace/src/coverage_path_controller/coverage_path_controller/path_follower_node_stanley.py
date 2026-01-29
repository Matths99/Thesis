import math
from typing import List, Tuple, Optional

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Bool, Int32, Float32, Float32MultiArray
from builtin_interfaces.msg import Time


# ======================
# Utility: quaternion -> yaw
# ======================
def quaternion_to_yaw(qx, qy, qz, qw):
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def angle_wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


# ============================================================
#                       STANLEY PATH FOLLOWER (DEBUG + METRICS)
# ============================================================
class PathFollower(Node):
    def __init__(self):
        super().__init__("path_follower")

        # --------------------------------------------------------
        # Parameters
        # --------------------------------------------------------
        self.declare_parameter("path_topic", "/mission_path")
        self.declare_parameter("odom_topic", "/omnicar/gt_odom")
        self.declare_parameter("cmd_vel_topic", "/controlled_vel_stanley")

        self.declare_parameter("control_rate_hz", 80.0)

        self.declare_parameter("goal_tolerance_xy", 0.10)
        self.declare_parameter("goal_tolerance_yaw", 0.15)

        self.declare_parameter("kp_orientation", 1.0)
        self.declare_parameter("max_linear_speed", 0.6)
        self.declare_parameter("max_angular_speed", 1.0)

        self.declare_parameter("stanley_k", 2.0)

        # Debug (avoid flooding /rosout)
        self.declare_parameter("debug_print", False)

        # --------------------------------------------------------
        # Get parameters
        # --------------------------------------------------------
        path_topic = self.get_parameter("path_topic").value
        odom_topic = self.get_parameter("odom_topic").value
        cmd_vel_topic = self.get_parameter("cmd_vel_topic").value

        self.control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        self.goal_tolerance_xy = float(self.get_parameter("goal_tolerance_xy").value)
        self.goal_tolerance_yaw = float(self.get_parameter("goal_tolerance_yaw").value)

        self.kp_orientation = float(self.get_parameter("kp_orientation").value)
        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        self.max_angular_speed = float(self.get_parameter("max_angular_speed").value)
        self.stanley_k = float(self.get_parameter("stanley_k").value)

        self.debug_print = bool(self.get_parameter("debug_print").value)

        # --------------------------------------------------------
        # Internal state
        # --------------------------------------------------------
        self.path_points: List[Tuple[float, float]] = []
        self.path_yaws: List[float] = []
        self.has_path = False

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.has_pose = False

        self.goal_reached = False
        self.closest_index = 0  # monotonic index

        self.enabled = True

        # Metrics state
        self.path_length_plan = 0.0

        self._last_odom_xy: Optional[Tuple[float, float]] = None
        self.traveled_dist = 0.0

        # Active-time accounting (only when RUNNING)
        self._is_running = False
        self._t_running_start_sec: Optional[float] = None
        self.elapsed_active = 0.0

        # Start/end stamps for bag-friendly parsing
        self._t_start_msg: Optional[Time] = None
        self._t_end_msg: Optional[Time] = None

        # --------------------------------------------------------
        # ROS2 I/O
        # --------------------------------------------------------
        self.create_subscription(
            Bool, "/mission_manager/enable_path_follower", self.cb_enable, 10
        )

        self.create_subscription(Path, path_topic, self.path_callback, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_callback, 50)

        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)

        # ---- Debug publishers (for rosbag + plots)
        # Cross-track / heading error / dist-to-goal
        self.err_pub = self.create_publisher(Vector3Stamped, "/path_follower/error", 10)
        # Target index of closest point (monotonic)
        self.idx_pub = self.create_publisher(Int32, "/path_follower/target_idx", 10)
        # Compact debug vector (PlotJuggler-friendly)
        self.debug_pub = self.create_publisher(
            Float32MultiArray, "/path_follower/debug", 10
        )

        # ---- Metrics publishers (rosbag-friendly)
        self.plan_len_pub = self.create_publisher(Float32, "/path_follower/path_length_plan_m", 10)
        self.traveled_pub = self.create_publisher(Float32, "/path_follower/traveled_dist_m", 10)
        self.elapsed_pub = self.create_publisher(Float32, "/path_follower/elapsed_active_s", 10)
        self.run_state_pub = self.create_publisher(Int32, "/path_follower/run_state", 10)
        self.t_start_pub = self.create_publisher(Time, "/path_follower/t_start", 10)
        self.t_end_pub = self.create_publisher(Time, "/path_follower/t_end", 10)

        # Timer
        dt = 1.0 / self.control_rate_hz if self.control_rate_hz > 0 else 0.05
        self.timer = self.create_timer(dt, self.control_loop)

        self.get_logger().info(
            f"Stanley PathFollower started. path_topic={path_topic}, "
            f"odom_topic={odom_topic}, cmd_vel_topic={cmd_vel_topic}, "
            f"debug_print={self.debug_print}"
        )

    # ============================================================
    # Time helpers
    # ============================================================
    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _now_time_msg(self) -> Time:
        return self.get_clock().now().to_msg()

    # ============================================================
    # Run-state helpers
    # ============================================================
    def _publish_run_state(self, state: int):
        # 0=IDLE, 1=RUNNING, 2=GOAL_REACHED, 3=DISABLED
        m = Int32()
        m.data = int(state)
        self.run_state_pub.publish(m)

    def _enter_running_if_needed(self):
        if self._is_running:
            return
        self._is_running = True
        self._t_running_start_sec = self._now_sec()
        if self._t_start_msg is None:
            self._t_start_msg = self._now_time_msg()
            self.t_start_pub.publish(self._t_start_msg)
        self._publish_run_state(1)

    def _leave_running_if_needed(self, publish_end: bool):
        if not self._is_running:
            return
        # accumulate elapsed active time
        if self._t_running_start_sec is not None:
            self.elapsed_active += max(0.0, self._now_sec() - self._t_running_start_sec)
        self._t_running_start_sec = None
        self._is_running = False

        if publish_end and (self._t_start_msg is not None):
            self._t_end_msg = self._now_time_msg()
            self.t_end_pub.publish(self._t_end_msg)

    def _reset_metrics(self):
        self.traveled_dist = 0.0
        self._last_odom_xy = None

        self.elapsed_active = 0.0
        self._t_running_start_sec = None
        self._is_running = False

        self._t_start_msg = None
        self._t_end_msg = None

    # ============================================================
    # CALLBACKS
    # ============================================================
    def cb_enable(self, msg: Bool):
        self.enabled = bool(msg.data)

        if not self.enabled:
            # if we were running, close the running segment
            self._leave_running_if_needed(publish_end=True)

            self._publish_zero()
            self._publish_debug(
                idx=self.closest_index,
                seg_yaw=float("nan"),
                yaw_err=0.0,
                cte_signed=0.0,
                omega_stanley=0.0,
                omega_heading=0.0,
                omega=0.0,
                v=0.0,
                saturated=False,
                dist_to_goal=float("nan"),
            )
            self._publish_run_state(3)
            self.get_logger().warn("[Stanley] DISABLED via Mission Manager.")

    def path_callback(self, msg: Path):
        if not msg.poses:
            self.get_logger().error("[Stanley] Received EMPTY path.")
            self.path_points = []
            self.path_yaws = []
            self.has_path = False
            self.path_length_plan = 0.0
            self.plan_len_pub.publish(Float32(data=0.0))
            # stop run if any
            self._leave_running_if_needed(publish_end=True)
            self._publish_run_state(0)
            return

        pts = []
        yaws = []

        for pose_st in msg.poses:
            x = pose_st.pose.position.x
            y = pose_st.pose.position.y
            q = pose_st.pose.orientation
            yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
            pts.append((x, y))
            yaws.append(yaw)

        self.path_points = pts
        self.path_yaws = yaws
        self.has_path = True
        self.goal_reached = False
        self.closest_index = 0

        # reset metrics for a fresh run
        self._reset_metrics()

        # compute planned length
        L = 0.0
        for i in range(len(pts) - 1):
            x1, y1 = pts[i]
            x2, y2 = pts[i + 1]
            L += math.hypot(x2 - x1, y2 - y1)
        self.path_length_plan = float(L)
        self.plan_len_pub.publish(Float32(data=self.path_length_plan))

        self._publish_run_state(0)
        self.get_logger().info(f"[Stanley] Loaded path with {len(pts)} points. L_plan={self.path_length_plan:.3f} m")

    def odom_callback(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.robot_x = float(p.x)
        self.robot_y = float(p.y)
        self.robot_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.has_pose = True

        # integrate traveled distance only when controller is effectively running
        if self.enabled and self.has_path and (not self.goal_reached):
            xy = (self.robot_x, self.robot_y)
            if self._last_odom_xy is not None:
                dx = xy[0] - self._last_odom_xy[0]
                dy = xy[1] - self._last_odom_xy[1]
                self.traveled_dist += math.hypot(dx, dy)
            self._last_odom_xy = xy
        else:
            # avoid a big jump when re-enabling
            self._last_odom_xy = (self.robot_x, self.robot_y)

    # ============================================================
    # UTILITY FUNCTIONS
    # ============================================================
    def _publish_zero(self):
        self.cmd_pub.publish(Twist())

    def _distance(self, x1, y1, x2, y2) -> float:
        return math.hypot(x2 - x1, y2 - y1)

    def _find_closest_index_incremental(self) -> int:
        if not self.path_points:
            return 0

        n = len(self.path_points)
        if self.closest_index >= n:
            self.closest_index = n - 1

        idx = self.closest_index
        rx, ry = self.robot_x, self.robot_y

        def dist(i):
            px, py = self.path_points[i]
            return self._distance(rx, ry, px, py)

        best_i = idx
        best_d = dist(idx)

        improved = True
        while improved and best_i < n - 1:
            improved = False
            next_i = best_i + 1
            next_d = dist(next_i)
            if next_d < best_d:
                best_d = next_d
                best_i = next_i
                improved = True

        return best_i

    def _publish_error(self, cte_signed: float, yaw_err: float, dist_to_goal: float):
        msg = Vector3Stamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.vector.x = float(cte_signed)
        msg.vector.y = float(yaw_err)
        msg.vector.z = float(dist_to_goal)
        self.err_pub.publish(msg)

    def _publish_debug(
        self,
        idx: int,
        seg_yaw: float,
        yaw_err: float,
        cte_signed: float,
        omega_stanley: float,
        omega_heading: float,
        omega: float,
        v: float,
        saturated: bool,
        dist_to_goal: float,
    ):
        # target index
        imsg = Int32()
        imsg.data = int(idx)
        self.idx_pub.publish(imsg)

        # compact vector (documented order):
        # [idx, seg_yaw, robot_yaw, yaw_err, cte_signed, omega_stanley, omega_heading, omega, v, saturated(0/1), dist_to_goal]
        dmsg = Float32MultiArray()
        dmsg.data = [
            float(idx),
            float(seg_yaw),
            float(self.robot_yaw),
            float(yaw_err),
            float(cte_signed),
            float(omega_stanley),
            float(omega_heading),
            float(omega),
            float(v),
            1.0 if saturated else 0.0,
            float(dist_to_goal),
        ]
        self.debug_pub.publish(dmsg)

        self._publish_error(cte_signed, yaw_err, dist_to_goal)

        # publish metrics at same cadence
        self.traveled_pub.publish(Float32(data=float(self.traveled_dist)))
        self.elapsed_pub.publish(Float32(data=float(self._elapsed_active_live())))
        # keep plan length visible
        self.plan_len_pub.publish(Float32(data=float(self.path_length_plan)))

    def _elapsed_active_live(self) -> float:
        # elapsed_active + current running segment (if any)
        if self._is_running and (self._t_running_start_sec is not None):
            return float(self.elapsed_active + max(0.0, self._now_sec() - self._t_running_start_sec))
        return float(self.elapsed_active)

    # ============================================================
    # CONTROL LOOP (STANLEY)
    # ============================================================
    def control_loop(self):
        # state publishing even when idle
        if not self.enabled:
            self._publish_run_state(3)
            return
        if not (self.has_path and self.has_pose):
            self._publish_run_state(0)
            return
        if not self.path_points:
            self._publish_run_state(0)
            return

        if self.goal_reached:
            # close running time if still open
            self._leave_running_if_needed(publish_end=False)

            self._publish_zero()
            self._publish_debug(
                idx=self.closest_index,
                seg_yaw=float("nan"),
                yaw_err=0.0,
                cte_signed=0.0,
                omega_stanley=0.0,
                omega_heading=0.0,
                omega=0.0,
                v=0.0,
                saturated=False,
                dist_to_goal=0.0,
            )
            self._publish_run_state(2)
            return

        # we are effectively running
        self._enter_running_if_needed()

        n = len(self.path_points)

        # -------------------------
        # Goal check
        # -------------------------
        gx, gy = self.path_points[-1]
        dist_to_goal = self._distance(self.robot_x, self.robot_y, gx, gy)

        if dist_to_goal < self.goal_tolerance_xy:
            goal_yaw = self.path_yaws[-1]
            e_yaw_goal = angle_wrap(goal_yaw - self.robot_yaw)

            if abs(e_yaw_goal) < self.goal_tolerance_yaw:
                self.goal_reached = True

                # close running and publish end stamp
                self._leave_running_if_needed(publish_end=True)

                self._publish_zero()
                self.get_logger().warn("[Stanley] Goal reached.")
                self._publish_debug(
                    idx=n - 1,
                    seg_yaw=goal_yaw,
                    yaw_err=e_yaw_goal,
                    cte_signed=0.0,
                    omega_stanley=0.0,
                    omega_heading=0.0,
                    omega=0.0,
                    v=0.0,
                    saturated=False,
                    dist_to_goal=dist_to_goal,
                )
                self._publish_run_state(2)
                return

        # -------------------------
        # Closest index (monotonic)
        # -------------------------
        idx = self._find_closest_index_incremental()
        if idx > self.closest_index + 3:
            self.get_logger().warn(
                f"[Stanley DEBUG] LARGE JUMP in closest_index! {self.closest_index}->{idx}"
            )
        self.closest_index = idx

        px, py = self.path_points[idx]

        # -------------------------
        # Segment direction
        # -------------------------
        if idx < n - 1:
            x2, y2 = self.path_points[idx + 1]
            seg_yaw = math.atan2(y2 - py, x2 - px)
        else:
            x1, y1 = self.path_points[idx - 1]
            seg_yaw = math.atan2(py - y1, px - x1)

        # -------------------------
        # Errors: heading + lateral
        # -------------------------
        yaw_err = angle_wrap(seg_yaw - self.robot_yaw)

        dx = px - self.robot_x
        dy = py - self.robot_y

        cos_t = math.cos(seg_yaw)
        sin_t = math.sin(seg_yaw)

        cte_signed = (-sin_t * dx + cos_t * dy)  # signed cross-track error

        # -------------------------
        # Stanley control law
        # -------------------------
        v = float(self.max_linear_speed)
        if abs(v) < 1e-3:
            v = 1e-3

        omega_stanley = math.atan2(self.stanley_k * cte_signed, v)
        omega_heading = yaw_err * self.kp_orientation
        omega = omega_stanley + omega_heading

        # Saturate
        saturated = False
        if omega > self.max_angular_speed:
            omega = self.max_angular_speed
            saturated = True
        elif omega < -self.max_angular_speed:
            omega = -self.max_angular_speed
            saturated = True

        # -------------------------
        # Publish command
        # -------------------------
        cmd = Twist()
        cmd.linear.x = v
        cmd.linear.y = 0.0
        cmd.angular.z = omega
        self.cmd_pub.publish(cmd)

        # -------------------------
        # Debug topics (for plots)
        # -------------------------
        self._publish_debug(
            idx=idx,
            seg_yaw=seg_yaw,
            yaw_err=yaw_err,
            cte_signed=cte_signed,
            omega_stanley=omega_stanley,
            omega_heading=omega_heading,
            omega=omega,
            v=v,
            saturated=saturated,
            dist_to_goal=dist_to_goal,
        )

        self._publish_run_state(1)

        # Optional console spam (disabled by default)
        if self.debug_print:
            self.get_logger().info(
                "\n[STANLEY DEBUG]\n"
                f"  index        : {idx}/{n-1}\n"
                f"  seg_yaw      : {seg_yaw:.3f} rad\n"
                f"  robot_yaw    : {self.robot_yaw:.3f}\n"
                f"  yaw_err      : {yaw_err:.3f}\n"
                f"  cte_signed   : {cte_signed:.3f}\n"
                f"  omega_stanley: {omega_stanley:.3f}\n"
                f"  omega_heading: {omega_heading:.3f}\n"
                f"  omega_final  : {omega:.3f} {'(SAT)' if saturated else ''}\n"
                f"  v            : {v:.3f}\n"
                f"  dist_goal    : {dist_to_goal:.3f}\n"
                f"  traveled_m   : {self.traveled_dist:.3f}\n"
                f"  elapsed_s    : {self._elapsed_active_live():.3f}\n"
                f"  robot_pos    : ({self.robot_x:.2f}, {self.robot_y:.2f})\n"
                f"  path_point   : ({px:.2f}, {py:.2f})\n"
            )


def main(args=None):
    rclpy.init(args=args)
    node = PathFollower()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
