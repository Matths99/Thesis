#!/usr/bin/env python3
import time
import math
from typing import Optional, Dict, List

import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Twist, PointStamped, Vector3Stamped, TwistStamped
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Bool, Float32


# ============================================================
# Utility
# ============================================================
def angle_wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def clamp(x, lo, hi):
    return float(max(lo, min(hi, x)))


def ema(prev: float, new: float, rho: float) -> float:
    rho = clamp(rho, 0.0, 1.0)
    return (1.0 - rho) * float(prev) + rho * float(new)


# ============================================================
# Node
# ============================================================
class PBVS_PlannerLookAt_VxOnly(Node):
    """
    PBVS bearing–range (vx + yaw), integrato con:
      - mission_manager: /mission_manager/enable_pbvs
      - planner (se ref_mode="planner"): /ibvs/desired_feature , /ibvs/desired_distance
      - baseline (se ref_mode="fixed"): u* e d* fissati da parametri
      - exit INSPECTION: pubblica /mission_manager/investigation_done

    Debug topics:
      - /pbvs/error        (Vector3Stamped): e_u(px), e_v(=0), e_d_raw(m)
      - /pbvs/cmd_raw      (TwistStamped): cmd pre clamp/rate/vmin
      - /pbvs/cmd_sat      (TwistStamped): cmd finale
      - /pbvs/d_current    (Float32): d corrente usata
      - /pbvs/e_d_used     (Float32): e_d usata dopo EMA+tanh
      - /pbvs/theta_debug  (Vector3Stamped): theta, theta_ref, e_theta_used
    """

    def __init__(self):
        super().__init__("pbvs_planner_lookat_vx_only")

        # =========================
        # Reference mode (NEW)
        # =========================
        # "planner" (default): usa /ibvs/desired_feature e /ibvs/desired_distance
        # "fixed": baseline vecchia versione (u* fisso, d* fisso)
        self.declare_parameter("ref_mode", "planner")  # "planner" | "fixed"
        self.declare_parameter("fixed_d_star_m", 1)  # baseline: distanza desiderata
        # baseline: u* in pixel; se <0 usa centro immagine (cx) quando disponibile
        self.declare_parameter("fixed_u_star_px", -1.0)

        # =========================
        # Parameters (control)
        # =========================
        self.declare_parameter("lambda_yaw", 3.0)
        self.declare_parameter("lambda_d", 5.0)

        # self.declare_parameter("publish_rate_hz", 40.0)
        self.declare_parameter("publish_rate_hz", 160.0)

        self.declare_parameter("limit_vx", 0.6)
        self.declare_parameter("limit_w", 1.5)

        # vmin
        self.declare_parameter("use_vmin", True)
        self.declare_parameter("vmin", 0.25)
        self.declare_parameter("ed_deadzone", 0.03)
        self.declare_parameter("ed_hysteresis", 0.01)

        # Filtering
        self.declare_parameter("use_ema_error", True)
        self.declare_parameter("ema_rho_alpha", 0.25)
        self.declare_parameter("ema_rho_ed", 0.20)

        # shaping
        self.declare_parameter("use_tanh_shaping", True)
        self.declare_parameter("tanh_alpha_scale_rad", 0.12)
        self.declare_parameter("tanh_ed_scale_m", 0.20)

        # rate limit
        self.declare_parameter("rate_limit_vx", 0.6)
        self.declare_parameter("rate_limit_w", 1.5)

        # data freshness
        self.declare_parameter("stale_timeout_s", 1.0)
        self.declare_parameter("hold_last_cmd_on_pose_stale", True)

        # Dead-reckoning fallback
        self.declare_parameter("enable_deadreck_pose_stale", True)
        self.declare_parameter("enable_cmd_zero_kick", True)
        self.declare_parameter("cmd_zero_eps", 1e-3)
        self.declare_parameter("deadreck_use_vmin", True)
        self.declare_parameter("deadreck_vx_fixed", 0.08)

        # Command-hold fallback
        self.declare_parameter("enable_cmd_hold", True)
        self.declare_parameter("cmd_hold_timeout_s", 0.35)
        self.declare_parameter("cmd_hold_hard_timeout_s", 0.80)
        self.declare_parameter("cmd_hold_decay", 1.0)

        # DONE condition
        self.declare_parameter("done_enable", True)
        self.declare_parameter("done_conf_thresh", 0.85)
        self.declare_parameter("done_conf_N", 5)
        self.declare_parameter("done_require_error", False)
        self.declare_parameter("done_yaw_tol_rad", 0.03)
        self.declare_parameter("done_dist_tol_m", 0.08)

        # Safe at launch
        self.declare_parameter("require_enable_message", True)

        # Debug
        self.declare_parameter("debug_enable", True)
        self.declare_parameter("debug_period_s", 0.50)
        self.declare_parameter("debug_log_stale", True)
        self.declare_parameter("debug_log_hold", True)
        self.declare_parameter("debug_log_cmd", True)

        # =========================
        # State
        # =========================
        self.pose_est = None
        self.u_star_px = None
        self.d_star = None
        self.fx = None
        self.cx = None

        self.enable_pbvs = True
        self._received_enable = True

        self.t_pose = None
        self.t_ref = None
        self.t_dref = None
        self.t_cam = None

        self.d_hat = None
        self.t_d_hat = None

        self.alpha_ema = None
        self.ed_ema = None

        self.prev_vx = 0.0
        self.prev_wz = 0.0
        self.prev_t_cmd = time.time()

        self.last_valid_cmd = Twist()
        self.t_last_valid_cmd = None

        self.conf_left = 0.0
        self.conf_right = 0.0
        self._conf_consec = 0
        self._done_latched = False
        self._done_prev_pub: Optional[bool] = None

        self._t_last_debug = 0.0
        self._t_last_event = 0.0

        # =========================
        # ROS I/O
        # =========================
        self.create_subscription(PoseStamped, "/yolo_pose_cam", self.pose_cb, 10)

        # planner refs (rimangono sottoscritti per compatibilità; in fixed li ignoriamo)
        self.create_subscription(PointStamped, "/ibvs/desired_feature", self.ref_cb, 10)
        self.create_subscription(Float32, "/ibvs/desired_distance", self.dstar_cb, 10)

        self.create_subscription(CameraInfo, "/omnicar/camera_left_info", self.caminfo_cb, 10)
        self.create_subscription(Bool, "/mission_manager/enable_pbvs", self.enable_pbvs_cb, 10)

        self.create_subscription(Float32, "/yolo_confidence_left", self.conf_left_cb, 10)
        self.create_subscription(Float32, "/yolo_confidence_right", self.conf_right_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, "/controlled_vel_pbvs", 10)
        self.done_pub = self.create_publisher(Bool, "/mission_manager/investigation_done", 10)

        self.err_pub = self.create_publisher(Vector3Stamped, "/pbvs/error", 10)
        self.cmd_raw_pub = self.create_publisher(TwistStamped, "/pbvs/cmd_raw", 10)
        self.cmd_sat_pub = self.create_publisher(TwistStamped, "/pbvs/cmd_sat", 10)

        self.d_current_pub = self.create_publisher(Float32, "/pbvs/d_current", 10)
        self.ed_used_pub = self.create_publisher(Float32, "/pbvs/e_d_used", 10)
        self.theta_dbg_pub = self.create_publisher(Vector3Stamped, "/pbvs/theta_debug", 10)

        dt = 1.0 / float(self.get_parameter("publish_rate_hz").value)
        self.timer = self.create_timer(dt, self.control_loop)

        self.get_logger().info(
            "PBVS_PlannerLookAt_VxOnly RUNNING. "
            f"ref_mode={self.get_parameter('ref_mode').value} (planner|fixed)"
        )

    # ============================================================
    # Callbacks
    # ============================================================
    def pose_cb(self, msg: PoseStamped):
        p = msg.pose.position
        self.pose_est = np.array([p.x, p.y, p.z], dtype=float)
        self.t_pose = time.time()
        try:
            d_meas = float(math.hypot(float(p.x), float(p.y)))
            if math.isfinite(d_meas) and d_meas > 1e-6:
                self.d_hat = d_meas
                self.t_d_hat = self.t_pose
        except Exception:
            pass

    def ref_cb(self, msg: PointStamped):
        # in fixed mode si può ignorare (ma lasciamo comunque aggiornare lo state)
        self.u_star_px = float(msg.point.x)
        self.t_ref = time.time()

    def dstar_cb(self, msg: Float32):
        d = float(msg.data)
        if math.isfinite(d) and d > 1e-6:
            self.d_star = d
            self.t_dref = time.time()

    def caminfo_cb(self, msg: CameraInfo):
        self.fx = float(msg.k[0])
        self.cx = float(msg.k[2])
        self.t_cam = time.time()

    def enable_pbvs_cb(self, msg: Bool):
        new = bool(msg.data)
        old = bool(self.enable_pbvs)
        self._received_enable = True
        self.enable_pbvs = new

        if old and (not new):
            self.stop()
            self._reset_done()
            self._publish_done(False)

        if self._dbg() and (old != new):
            self.get_logger().info(f"[PBVS] enable_pbvs -> {new}")

    def conf_left_cb(self, msg: Float32):
        self.conf_left = float(msg.data)

    def conf_right_cb(self, msg: Float32):
        self.conf_right = float(msg.data)

    # ============================================================
    # Helpers
    # ============================================================
    def _dbg(self) -> bool:
        return bool(self.get_parameter("debug_enable").value)

    def _now_stamp(self):
        return self.get_clock().now().to_msg()

    def _publish_done(self, done: bool):
        m = Bool()
        m.data = bool(done)
        self.done_pub.publish(m)
        self._done_prev_pub = bool(done)

    def _reset_done(self):
        self._conf_consec = 0
        self._done_latched = False
        self._done_prev_pub = None

    def stop(self):
        self.prev_vx = 0.0
        self.prev_wz = 0.0
        self.cmd_pub.publish(Twist())

        zs = TwistStamped()
        zs.header.stamp = self._now_stamp()
        zs.header.frame_id = "base_link"
        zs.twist = Twist()
        self.cmd_sat_pub.publish(zs)

    def pixel_to_angle(self, u):
        return float(math.atan2(u - self.cx, self.fx + 1e-12))

    def angle_to_pixel(self, theta):
        if self.fx is None or self.cx is None:
            return float("nan")
        return float(self.fx * math.tan(theta) + self.cx)

    def is_stale(self, now, t_msg, timeout):
        return (t_msg is None) or ((now - t_msg) > timeout)

    def rate_limit(self, cmd, prev, max_rate, dt):
        max_delta = max_rate * dt
        return prev + clamp(cmd - prev, -max_delta, +max_delta)

    def tanh_shape(self, x, scale):
        scale = max(1e-9, scale)
        return scale * math.tanh(x / scale)

    def _log_stale(self, now: float, bad: List[str], ages: Dict[str, float]):
        if not self._dbg() or (not bool(self.get_parameter("debug_log_stale").value)):
            return
        thr = 0.35
        if (now - self._t_last_event) < thr:
            return
        self._t_last_event = now
        self.get_logger().warn(
            f"[PBVS STALE] bad={bad} | ages(s): "
            f"pose={ages.get('pose', float('inf')):.3f} "
            f"cam={ages.get('cam', float('inf')):.3f} "
            f"u*={ages.get('ref', float('inf')):.3f} "
            f"d*={ages.get('dref', float('inf')):.3f}"
        )

    def _publish_pbvs_error(self, e_u_px: float, e_v_px: float, e_d_m: float):
        m = Vector3Stamped()
        m.header.stamp = self._now_stamp()
        m.header.frame_id = "camera"
        m.vector.x = float(e_u_px)
        m.vector.y = float(e_v_px)
        m.vector.z = float(e_d_m)
        self.err_pub.publish(m)

    def _publish_theta_debug(self, theta: float, theta_ref: float, e_theta_used: float):
        m = Vector3Stamped()
        m.header.stamp = self._now_stamp()
        m.header.frame_id = "camera"
        m.vector.x = float(theta)
        m.vector.y = float(theta_ref)
        m.vector.z = float(e_theta_used)
        self.theta_dbg_pub.publish(m)

    def _publish_cmd_stamped(self, pub, vx: float, wz: float, frame_id: str):
        m = TwistStamped()
        m.header.stamp = self._now_stamp()
        m.header.frame_id = frame_id
        m.twist.linear.x = float(vx)
        m.twist.angular.z = float(wz)
        pub.publish(m)

    def _publish_last_valid_cmd(self) -> bool:
        if self.t_last_valid_cmd is None:
            return False

        cmd = Twist()
        cmd.linear.x = float(self.last_valid_cmd.linear.x)
        cmd.angular.z = float(self.last_valid_cmd.angular.z)

        cmd.linear.x = clamp(cmd.linear.x, -float(self.get_parameter("limit_vx").value), float(self.get_parameter("limit_vx").value))
        cmd.angular.z = clamp(cmd.angular.z, -float(self.get_parameter("limit_w").value), float(self.get_parameter("limit_w").value))

        self.cmd_pub.publish(cmd)
        self._publish_cmd_stamped(self.cmd_sat_pub, cmd.linear.x, cmd.angular.z, "base_link")

        self.prev_vx = float(cmd.linear.x)
        self.prev_wz = float(cmd.angular.z)
        return True

    def _publish_hold_if_needed(self, now: float) -> bool:
        if not bool(self.get_parameter("enable_cmd_hold").value):
            return False

        hold_to = float(self.get_parameter("cmd_hold_timeout_s").value)
        hard_to = float(self.get_parameter("cmd_hold_hard_timeout_s").value)

        if self.t_last_valid_cmd is None:
            return False

        age = now - float(self.t_last_valid_cmd)
        if age > hard_to:
            self.stop()
            return True

        if age <= hold_to:
            decay = clamp(float(self.get_parameter("cmd_hold_decay").value), 0.0, 1.0)
            cmd = Twist()
            cmd.linear.x = float(self.last_valid_cmd.linear.x) * decay
            cmd.angular.z = float(self.last_valid_cmd.angular.z) * decay

            cmd.linear.x = clamp(cmd.linear.x, -float(self.get_parameter("limit_vx").value), float(self.get_parameter("limit_vx").value))
            cmd.angular.z = clamp(cmd.angular.z, -float(self.get_parameter("limit_w").value), float(self.get_parameter("limit_w").value))

            self.cmd_pub.publish(cmd)
            self._publish_cmd_stamped(self.cmd_sat_pub, cmd.linear.x, cmd.angular.z, "base_link")

            self.prev_vx = float(cmd.linear.x)
            self.prev_wz = float(cmd.angular.z)
            return True

        remaining = max(1e-6, hard_to - hold_to)
        s = clamp((age - hold_to) / remaining, 0.0, 1.0)
        gain = 1.0 - s

        cmd = Twist()
        cmd.linear.x = float(self.last_valid_cmd.linear.x) * gain
        cmd.angular.z = float(self.last_valid_cmd.angular.z) * gain

        cmd.linear.x = clamp(cmd.linear.x, -float(self.get_parameter("limit_vx").value), float(self.get_parameter("limit_vx").value))
        cmd.angular.z = clamp(cmd.angular.z, -float(self.get_parameter("limit_w").value), float(self.get_parameter("limit_w").value))

        self.cmd_pub.publish(cmd)
        self._publish_cmd_stamped(self.cmd_sat_pub, cmd.linear.x, cmd.angular.z, "base_link")

        self.prev_vx = float(cmd.linear.x)
        self.prev_wz = float(cmd.angular.z)
        return True

    def _update_done(self, e_theta: float, e_d: float):
        if not bool(self.get_parameter("done_enable").value):
            if self._done_prev_pub is None or self._done_prev_pub is True:
                self._publish_done(False)
            return

        conf = 0.5 * (float(self.conf_left) + float(self.conf_right))
        thr = float(self.get_parameter("done_conf_thresh").value)
        N = int(self.get_parameter("done_conf_N").value)

        if conf >= thr:
            self._conf_consec += 1
        else:
            self._conf_consec = 0

        done_by_conf = (self._conf_consec >= N)

        require_err = bool(self.get_parameter("done_require_error").value)
        if require_err:
            yaw_tol = float(self.get_parameter("done_yaw_tol_rad").value)
            dist_tol = float(self.get_parameter("done_dist_tol_m").value)
            done_by_err = (abs(e_theta) <= yaw_tol) and (abs(e_d) <= dist_tol)
        else:
            done_by_err = True

        done = bool(done_by_conf and done_by_err)

        if done and (not self._done_latched):
            self._done_latched = True

        if self._done_prev_pub is None or bool(self._done_latched) != bool(self._done_prev_pub):
            self._publish_done(self._done_latched)

    # ============================================================
    # Reference selection (NEW)
    # ============================================================
    def _get_refs(self, now: float):
        mode = str(self.get_parameter("ref_mode").value).strip().lower()

        if mode == "fixed":
            # u* fisso: se fixed_u_star_px < 0 -> usa cx appena disponibile
            u_fix = float(self.get_parameter("fixed_u_star_px").value)
            if (u_fix < 0.0) and (self.cx is not None):
                u_star = float(self.cx)
            else:
                u_star = float(u_fix)

            d_star = float(self.get_parameter("fixed_d_star_m").value)
            # in fixed mode consideriamo "ref always fresh"
            return u_star, d_star, False  # ref_stale=False

        # default: planner
        ref_missing = (self.u_star_px is None) or (self.d_star is None)
        stale_to = float(self.get_parameter("stale_timeout_s").value)
        ref_stale = (self.is_stale(now, self.t_ref, stale_to) or self.is_stale(now, self.t_dref, stale_to))
        if ref_missing or ref_stale:
            return None, None, True
        return float(self.u_star_px), float(self.d_star), False

    # ============================================================
    # Control loop
    # ============================================================
    def control_loop(self):
        now = time.time()

        if bool(self.get_parameter("require_enable_message").value):
            if (not self._received_enable) and (not self.enable_pbvs):
                return

        if not bool(self.enable_pbvs):
            if self._done_prev_pub is None or self._done_prev_pub is True:
                self._publish_done(False)
            return

        if self.pose_est is None or self.fx is None or self.cx is None:
            return

        dt = max(1e-3, now - self.prev_t_cmd)
        self.prev_t_cmd = now

        stale_to = float(self.get_parameter("stale_timeout_s").value)

        pose_stale = self.is_stale(now, self.t_pose, stale_to)
        cam_stale = self.is_stale(now, self.t_cam, 5.0)

        if cam_stale:
            self.stop()
            self._reset_done()
            self._publish_done(False)
            return

        if pose_stale:
            if bool(self.get_parameter("enable_deadreck_pose_stale").value) and (self.d_star is not None):
                if self.d_hat is not None and math.isfinite(self.d_hat):
                    ed_dead = float(self.get_parameter("ed_deadzone").value)
                    e_d_hat = float(self.d_hat) - float(self.d_star)

                    if abs(e_d_hat) > ed_dead:
                        if bool(self.get_parameter("deadreck_use_vmin").value):
                            vmin = float(self.get_parameter("vmin").value)
                            vx_fb = (vmin if (e_d_hat > 0.0) else -vmin)
                        else:
                            vx0 = float(self.get_parameter("deadreck_vx_fixed").value)
                            vx_fb = (abs(vx0) if (e_d_hat > 0.0) else -abs(vx0))
                    else:
                        vx_fb = 0.0

                    vx_fb = clamp(vx_fb, -float(self.get_parameter("limit_vx").value), float(self.get_parameter("limit_vx").value))

                    cmd = Twist()
                    cmd.linear.x = float(vx_fb)
                    cmd.angular.z = 0.0
                    self.cmd_pub.publish(cmd)
                    self._publish_cmd_stamped(self.cmd_sat_pub, cmd.linear.x, cmd.angular.z, "base_link")

                    self.d_hat = max(0.05, float(self.d_hat) - float(cmd.linear.x) * dt)
                    self.t_d_hat = now

                    self.prev_vx = float(cmd.linear.x)
                    self.prev_wz = float(cmd.angular.z)

                    self._reset_done()
                    self._publish_done(False)
                    return

            if bool(self.get_parameter("hold_last_cmd_on_pose_stale").value):
                if self._publish_last_valid_cmd():
                    self._reset_done()
                    self._publish_done(False)
                    return

            self.stop()
            self._reset_done()
            self._publish_done(False)
            return

        # --- Select references (planner vs fixed)
        u_star, d_star, ref_stale = self._get_refs(now)
        if ref_stale or (u_star is None) or (d_star is None):
            if self._publish_hold_if_needed(now):
                self._reset_done()
                self._publish_done(False)
                return
            self.stop()
            self._reset_done()
            self._publish_done(False)
            return

        # -------------------------
        # Geometry
        # -------------------------
        x, y, _ = map(float, self.pose_est)
        d = math.hypot(x, y)
        d_safe = max(d, 1e-6)

        self.d_current_pub.publish(Float32(data=float(d)))

        # -------------------------
        # Errors (bearing-range)
        # -------------------------
        theta = math.atan2(y, x)
        theta_ref = self.pixel_to_angle(float(u_star))

        e_theta = angle_wrap(theta - theta_ref)
        e_d_raw = d - float(d_star)
        e_d = float(e_d_raw)

        u_meas = self.angle_to_pixel(theta)
        e_u_px = float(u_meas - float(u_star))
        e_v_px = 0.0

        self._publish_pbvs_error(e_u_px=e_u_px, e_v_px=e_v_px, e_d_m=e_d_raw)

        # EMA on errors
        if bool(self.get_parameter("use_ema_error").value):
            self.alpha_ema = e_theta if self.alpha_ema is None else ema(
                self.alpha_ema, e_theta, float(self.get_parameter("ema_rho_alpha").value)
            )
            self.ed_ema = e_d if self.ed_ema is None else ema(
                self.ed_ema, e_d, float(self.get_parameter("ema_rho_ed").value)
            )
            e_theta = float(self.alpha_ema)
            e_d = float(self.ed_ema)

        # shaping
        if bool(self.get_parameter("use_tanh_shaping").value):
            e_theta = self.tanh_shape(e_theta, float(self.get_parameter("tanh_alpha_scale_rad").value))
            e_d = self.tanh_shape(e_d, float(self.get_parameter("tanh_ed_scale_m").value))

        self.ed_used_pub.publish(Float32(data=float(e_d)))
        self._publish_theta_debug(theta, theta_ref, e_theta)

        # -------------------------
        # Desired rates
        # -------------------------
        lam_yaw = float(self.get_parameter("lambda_yaw").value)
        lam_d = float(self.get_parameter("lambda_d").value)

        theta_dot_des = -lam_yaw * e_theta
        d_dot_des = -lam_d * e_d

        # -------------------------
        # Jacobian
        # -------------------------
        J = np.array([
            [y / (d_safe * d_safe), -1.0],
            [-x / d_safe, 0.0]
        ], dtype=float)

        rhs = np.array([theta_dot_des, d_dot_des], dtype=float)

        v = np.linalg.pinv(J) @ rhs
        vx_raw, wz_raw = float(v[0]), float(v[1])

        self._publish_cmd_stamped(self.cmd_raw_pub, vx_raw, wz_raw, "base_link")

        # -------------------------
        # vmin + saturation
        # -------------------------
        vx_cmd, wz_cmd = vx_raw, wz_raw

        if bool(self.get_parameter("use_vmin").value):
            vmin = float(self.get_parameter("vmin").value)
            if abs(vx_cmd) < vmin and abs(e_d) > float(self.get_parameter("ed_deadzone").value):
                vx_cmd = (vmin if (e_d > 0.0) else -vmin)

        vx_cmd = clamp(vx_cmd, -float(self.get_parameter("limit_vx").value), float(self.get_parameter("limit_vx").value))
        wz_cmd = clamp(wz_cmd, -float(self.get_parameter("limit_w").value), float(self.get_parameter("limit_w").value))

        # -------------------------
        # Rate limit
        # -------------------------
        vx = self.rate_limit(vx_cmd, self.prev_vx, float(self.get_parameter("rate_limit_vx").value), dt)
        wz = self.rate_limit(wz_cmd, self.prev_wz, float(self.get_parameter("rate_limit_w").value), dt)

        self.prev_vx = vx
        self.prev_wz = wz

        # -------------------------
        # Anti-stall kick
        # -------------------------
        if bool(self.get_parameter("enable_cmd_zero_kick").value):
            eps = float(self.get_parameter("cmd_zero_eps").value)
            ed_dead = float(self.get_parameter("ed_deadzone").value)
            if (abs(vx) <= eps) and (abs(wz) <= eps) and (abs(e_d) > ed_dead):
                if bool(self.get_parameter("deadreck_use_vmin").value):
                    vmin = float(self.get_parameter("vmin").value)
                    vx = (vmin if (e_d > 0.0) else -vmin)
                else:
                    vx0 = float(self.get_parameter("deadreck_vx_fixed").value)
                    vx = (abs(vx0) if (e_d > 0.0) else -abs(vx0))
                vx = clamp(vx, -float(self.get_parameter("limit_vx").value), float(self.get_parameter("limit_vx").value))
                self.prev_vx = float(vx)
                self.prev_wz = float(wz)

        # -------------------------
        # Publish + store last valid cmd
        # -------------------------
        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.angular.z = float(wz)
        self.cmd_pub.publish(cmd)

        self._publish_cmd_stamped(self.cmd_sat_pub, vx, wz, "base_link")

        self.last_valid_cmd = cmd
        self.t_last_valid_cmd = now

        # -------------------------
        # DONE update
        # -------------------------
        self._update_done(e_theta=e_theta, e_d=e_d)

    # ============================================================
    # END
    # ============================================================


def main():
    rclpy.init()
    node = PBVS_PlannerLookAt_VxOnly()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
