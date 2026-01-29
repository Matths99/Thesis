import os
import time
import math
from typing import Optional, Tuple

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from std_msgs.msg import Bool, Float32, Float32MultiArray
from geometry_msgs.msg import PointStamped, PoseStamped


def clamp(v: float, lo: float, hi: float) -> float:
    return float(max(lo, min(hi, v)))


class ConfidenceGradientPlanner(Node):
    """
    Planner di reference (u*, v*) e d* per INSPECTION.

    Gate:
      - /mission_manager/enable_pbvs (Bool)

    Inputs:
      - /yolo_feature (PointStamped): current (u,v) in px
      - /yolo_conf_area (PointStamped): point.x=area_left_px^2, point.y=conf_left
      - /yolo_pose_cam (PoseStamped): to compute d_cur

    Outputs:
      - /ibvs/desired_feature (PointStamped): u*, v*
      - /ibvs/desired_distance (Float32): d*

    Added debug topics for rosbag/plots:
      - /planner/s      (Float32): s = sqrt(area)
      - /planner/B      (Float32): B(s) (interpolated)
      - /planner/dB     (Float32): dB/ds (interpolated)
      - /planner/d2B    (Float32): d2B/ds2 (interpolated)
      - /planner/debug  (Float32MultiArray): compact vector of key quantities

    /planner/debug layout (documented):
      [enabled(0/1),
       u, v,
       u_star, v_star,
       area_px2, s,
       conf_left,
       d_cur, d_star,
       dBds, d2Bds2,
       dt,
       dir_sign,
       d_rate_mps,
       delta_d]

    NOTE (modified behavior):
      - d* update from B(s) is now STEP-based and anchored to d_cur (no time-integration drift).
      - optional EMA filtering on s = sqrt(area) to reduce noise-induced flips.
    """

    def __init__(self):
        super().__init__("confidence_gradient_planner")

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.VOLATILE

        # -----------------------------
        # Parameters (image + H prior)
        # -----------------------------
        self.declare_parameter("img_w", 1920.0)
        self.declare_parameter("img_h", 1080.0)

        self.declare_parameter("use_H_prior", True)
        self.declare_parameter(
            "H_path",
            "/home/matths/Desktop/dati_esperimenti/Scripts/prior_heatmap_outputs/H_gaussian.npy",
        )
        self.declare_parameter("step_px", 20.0)

        self.declare_parameter("min_grad_norm", 1e-6)

        # -----------------------------
        # d* control via B(s)
        # -----------------------------
        self.declare_parameter("use_B_prior", True)
        self.declare_parameter("B_path", "/home/matths/Desktop/dati_esperimenti/B_prior_final.npy")
        self.declare_parameter("Bs_min_abs_grad", 1e-4)

        # rate shaping (m/s)  (kept for backward compatibility / debug layout; no longer drives d* directly)
        self.declare_parameter("d_rate_min_mps", 0.10)
        self.declare_parameter("d_rate_max_mps", 0.40)
        self.declare_parameter("grad_scale", 0.02)
        self.declare_parameter("curv_gain", 1.0)
        self.declare_parameter("curv_scale", 0.10)

        # NEW: step shaping (m) for d* update (gradient-based, non-integrative)
        self.declare_parameter("d_step_min_m", 0.10)
        self.declare_parameter("d_step_max_m", 0.50)

        # NEW: optional EMA on s = sqrt(area)
        self.declare_parameter("use_s_ema", True)
        self.declare_parameter("s_ema_rho", 0.25)

        # bounds on d*
        self.declare_parameter("distance_min_m", 0.4)
        self.declare_parameter("distance_max_m", 6)

        # fallback ONLY if d_cur missing at enable
        self.declare_parameter("fallback_distance_m", 0.8)

        # -----------------------------
        # Topics
        # -----------------------------
        self.declare_parameter("topic_enable_pbvs", "/mission_manager/enable_pbvs")
        self.declare_parameter("topic_yolo_feature", "/yolo_feature")
        self.declare_parameter("topic_yolo_conf_area", "/yolo_conf_area")
        self.declare_parameter("topic_yolo_pose_cam", "/yolo_pose_cam")

        self.declare_parameter("topic_desired_feature", "/ibvs/desired_feature")
        self.declare_parameter("topic_desired_distance", "/ibvs/desired_distance")

        self.declare_parameter("rate_hz", 40.0)

        # -----------------------------
        # Debug
        # -----------------------------
        self.declare_parameter("stale_timeout_s", 0.75)
        self.declare_parameter("debug_enable", True)
        self.declare_parameter("debug_period_s", 0.50)
        self.declare_parameter("debug_log_on_enable_edge", True)

        # -----------------------------
        # State
        # -----------------------------
        self.enable_pbvs = False

        self.last_u: Optional[float] = None
        self.last_v: Optional[float] = None
        self._last_feature_t: Optional[float] = None

        self.last_area_px2: Optional[float] = None
        self.last_conf_left: Optional[float] = None
        self._last_conf_area_t: Optional[float] = None

        self.d_cur: Optional[float] = None
        self._last_d_cur_t: Optional[float] = None

        # H prior
        self.H: Optional[np.ndarray] = None
        self.Gx: Optional[np.ndarray] = None
        self.Gy: Optional[np.ndarray] = None

        # B(s) prior
        self.s_grid: Optional[np.ndarray] = None
        self.B_vals: Optional[np.ndarray] = None
        self.dBds: Optional[np.ndarray] = None
        self.d2Bds2: Optional[np.ndarray] = None

        # NEW: filtered s memory
        self.s_ema: Optional[float] = None

        # last published
        self._last_u_star: Optional[float] = None
        self._last_v_star: Optional[float] = None
        self._last_d_star: Optional[float] = None
        self._last_step_info: str = "n/a"
        self._last_bs_info: str = "n/a"

        # timing
        self._t_last_debug = 0.0
        self._t_last_tick: Optional[float] = None

        # -----------------------------
        # Load H prior
        # -----------------------------
        if bool(self.get_parameter("use_H_prior").value):
            hpath = str(self.get_parameter("H_path").value).strip()
            if hpath and os.path.exists(hpath):
                self.H = np.load(hpath).astype(np.float32)
                self.Gy, self.Gx = np.gradient(self.H)
                self.get_logger().info(f"[planner] Loaded H prior: {hpath} | shape={self.H.shape}")
            else:
                self.get_logger().warn(
                    "[planner] use_H_prior=True but H_path missing/not found; fallback to center"
                )

        # -----------------------------
        # Load B(s) prior
        # -----------------------------
        if bool(self.get_parameter("use_B_prior").value):
            self._load_B_prior(str(self.get_parameter("B_path").value).strip())

        # -----------------------------
        # Subscribers
        # -----------------------------
        self.create_subscription(Bool, self.get_parameter("topic_enable_pbvs").value, self._cb_enable, qos)
        self.create_subscription(PointStamped, self.get_parameter("topic_yolo_feature").value, self._cb_feature, qos)
        self.create_subscription(PointStamped, self.get_parameter("topic_yolo_conf_area").value, self._cb_conf_area, qos)
        self.create_subscription(PoseStamped, self.get_parameter("topic_yolo_pose_cam").value, self._cb_pose_cam, qos)

        # -----------------------------
        # Publishers
        # -----------------------------
        self.pub_des_feat = self.create_publisher(PointStamped, self.get_parameter("topic_desired_feature").value, qos)
        self.pub_des_dist = self.create_publisher(Float32, self.get_parameter("topic_desired_distance").value, qos)

        # Debug publishers (for bag/plots)
        self.pub_s = self.create_publisher(Float32, "/planner/s", qos)
        self.pub_B = self.create_publisher(Float32, "/planner/B", qos)
        self.pub_dB = self.create_publisher(Float32, "/planner/dB", qos)
        self.pub_d2B = self.create_publisher(Float32, "/planner/d2B", qos)
        self.pub_dbg = self.create_publisher(Float32MultiArray, "/planner/debug", qos)

        # -----------------------------
        # Timer
        # -----------------------------
        rate_hz = float(self.get_parameter("rate_hz").value)
        self.timer = self.create_timer(1.0 / max(1e-3, rate_hz), self._tick)

        self.get_logger().info(
            "[planner] Ready. Gate via /mission_manager/enable_pbvs. "
            "Publishes /ibvs/desired_feature and /ibvs/desired_distance when enabled."
        )

    # ============================================================
    # Callbacks
    # ============================================================
    def _cb_enable(self, msg: Bool):
        new = bool(msg.data)
        old = bool(self.enable_pbvs)
        self.enable_pbvs = new

        # ON edge: initialize d* from current measured distance
        if (not old) and new:
            self._t_last_tick = None  # reset dt accumulation
            self.s_ema = None  # reset s filter on enable edge
            if self.d_cur is not None and math.isfinite(self.d_cur):
                self._last_d_star = float(self.d_cur)
                self._last_bs_info = f"enable ON -> init d* from d_cur={self.d_cur:.3f}"
            else:
                fb = float(self.get_parameter("fallback_distance_m").value)
                self._last_d_star = fb
                self._last_bs_info = f"enable ON -> d_cur missing -> fallback d*={fb:.3f}"

        if bool(self.get_parameter("debug_enable").value) and bool(
            self.get_parameter("debug_log_on_enable_edge").value
        ):
            if (not old) and new:
                self.get_logger().info("[planner] enable_pbvs: ON")
            elif old and (not new):
                self.get_logger().info("[planner] enable_pbvs: OFF")

    def _cb_feature(self, msg: PointStamped):
        self.last_u = float(msg.point.x)
        self.last_v = float(msg.point.y)
        self._last_feature_t = time.time()

    def _cb_conf_area(self, msg: PointStamped):
        a = float(msg.point.x)  # area px^2
        c = float(msg.point.y)  # conf

        # auto-fix if swapped
        if (c > 5.0) and (a <= 2.0):
            a, c = c, a
            if bool(self.get_parameter("debug_enable").value):
                self.get_logger().warn("[planner] /yolo_conf_area appears swapped -> auto-fixing (area<->conf)")

        self.last_area_px2 = a
        self.last_conf_left = c
        self._last_conf_area_t = time.time()

    def _cb_pose_cam(self, msg: PoseStamped):
        p = msg.pose.position
        # keep consistent with PBVS: d = sqrt(x^2 + y^2)
        d = math.hypot(float(p.x), float(p.y))
        if math.isfinite(d) and d > 1e-6:
            self.d_cur = float(d)
            self._last_d_cur_t = time.time()

    # ============================================================
    # Priors loading
    # ============================================================
    def _load_B_prior(self, bpath: str):
        if not bpath or not os.path.exists(bpath):
            self.get_logger().warn("[planner] B_path missing/not found -> B disabled")
            return
        try:
            data = np.load(bpath, allow_pickle=True)

            s_grid = None
            B_vals = None

            if hasattr(data, "files"):
                keys = list(data.files)
                for ks, kb in [("s_grid", "B_vals"), ("s", "B"), ("s_grid", "B"), ("s", "B_vals")]:
                    if (ks in keys) and (kb in keys):
                        s_grid = np.array(data[ks], dtype=float).reshape(-1)
                        B_vals = np.array(data[kb], dtype=float).reshape(-1)
                        break

            if s_grid is None or B_vals is None:
                arr = np.array(data, dtype=float)
                if arr.ndim == 2 and arr.shape[1] >= 2:
                    s_grid = arr[:, 0].reshape(-1)
                    B_vals = arr[:, 1].reshape(-1)

            if s_grid is None or B_vals is None or len(s_grid) < 5:
                self.get_logger().warn("[planner] Could not parse B(s) -> B disabled")
                return

            idx = np.argsort(s_grid)
            s_grid = s_grid[idx]
            B_vals = B_vals[idx]

            dBds = np.gradient(B_vals, s_grid)
            d2Bds2 = np.gradient(dBds, s_grid)

            self.s_grid = s_grid.astype(float)
            self.B_vals = B_vals.astype(float)
            self.dBds = dBds.astype(float)
            self.d2Bds2 = d2Bds2.astype(float)

            self.get_logger().info(
                f"[planner] Loaded B(s): {bpath} | N={len(self.s_grid)} "
                f"| s_range=[{self.s_grid[0]:.1f},{self.s_grid[-1]:.1f}]"
            )
        except Exception as e:
            self.get_logger().warn(f"[planner] Failed loading B(s) ({bpath}): {e} -> B disabled")

    # ============================================================
    # (u*,v*) from H
    # ============================================================
    def _desired_from_H(self, u: float, v: float, img_w: float, img_h: float) -> Tuple[float, float]:
        if self.H is None or self.Gx is None or self.Gy is None:
            self._last_step_info = "H missing -> center"
            return img_w * 0.5, img_h * 0.5

        Hh, Hw = self.H.shape[:2]
        ix = int(clamp(round((u / max(1.0, img_w - 1.0)) * (Hw - 1.0)), 0, Hw - 1))
        iy = int(clamp(round((v / max(1.0, img_h - 1.0)) * (Hh - 1.0)), 0, Hh - 1))

        gx = float(self.Gx[iy, ix])
        gy = float(self.Gy[iy, ix])
        gn = float((gx * gx + gy * gy) ** 0.5)

        if gn < float(self.get_parameter("min_grad_norm").value):
            self._last_step_info = f"grad too small (|g|={gn:.2e}) -> keep (u,v)"
            return u, v

        step = float(self.get_parameter("step_px").value)
        du = step * (gx / gn)
        dv = step * (gy / gn)

        u2 = clamp(u + du, 0.0, img_w - 1.0)
        v2 = clamp(v + dv, 0.0, img_h - 1.0)

        self._last_step_info = (
            f"H_idx=({ix},{iy}) g=({gx:+.2e},{gy:+.2e}) |g|={gn:.2e} "
            f"step={step:.1f} -> Δ=({du:+.2f},{dv:+.2f})"
        )
        return u2, v2

    # ============================================================
    # d* update from B(s): STEP-based (anchored to d_cur; no time-integration drift)
    # ============================================================
    def _update_d_star_from_Bs(
        self, d_prev: float, s_curr: float, dt: float
    ) -> Tuple[float, float, float, float, float, float]:
        """
        Returns:
          d_new, dBds(g), d2Bds2(c), direction(sign), rate_equiv(m/s), delta_d

        Modified behavior:
          - Uses gradient sign + magnitude to compute a STEP (meters), not a rate (m/s).
          - Anchors d* around current measured distance d_cur to avoid drift when robot is stuck.
          - rate_equiv is returned only for backward-compatible debug layout: rate_equiv = delta_d/dt.
        """
        if self.s_grid is None or self.dBds is None or self.d2Bds2 is None:
            self._last_bs_info = "B(s) missing -> hold d*"
            return d_prev, float("nan"), float("nan"), 0.0, 0.0, 0.0

        if self.d_cur is None or (not math.isfinite(self.d_cur)):
            self._last_bs_info = "d_cur missing -> hold d*"
            return d_prev, float("nan"), float("nan"), 0.0, 0.0, 0.0

        # clamp s within prior range
        s0 = float(self.s_grid[0])
        s1 = float(self.s_grid[-1])
        s = clamp(float(s_curr), s0, s1)

        g = float(np.interp(s, self.s_grid, self.dBds))
        c = float(np.interp(s, self.s_grid, self.d2Bds2))

        g_dead = float(self.get_parameter("Bs_min_abs_grad").value)
        if abs(g) < g_dead:
            self._last_bs_info = f"|dB/ds|<{g_dead:.1e} -> hold d*"
            return float(d_prev), g, c, 0.0, 0.0, 0.0

        # direction: g>0 => increase s to increase B => move closer => d* smaller
        direction = -1.0 if g > 0.0 else +1.0

        # slope factor in [0..1]
        g_scale = float(self.get_parameter("grad_scale").value)
        slope_factor = float(np.tanh(abs(g) / max(1e-9, g_scale)))

        # curvature reduction
        curv_gain = float(self.get_parameter("curv_gain").value)
        curv_scale = float(self.get_parameter("curv_scale").value)
        curv_norm = abs(c) / max(1e-9, curv_scale)
        curv_factor = 1.0 / (1.0 + curv_gain * curv_norm)

        step_min = float(self.get_parameter("d_step_min_m").value)
        step_max = float(self.get_parameter("d_step_max_m").value)
        step = (step_min + (step_max - step_min) * slope_factor) * curv_factor  # [m]

        delta_d = direction * step  # [m]

        d_min = float(self.get_parameter("distance_min_m").value)
        d_max = float(self.get_parameter("distance_max_m").value)

        # anchor around current measured distance (prevents drift)
        d_new = clamp(float(self.d_cur) + delta_d, d_min, d_max)

        rate_equiv = (delta_d / dt) if (dt is not None and dt > 1e-6) else 0.0

        self._last_bs_info = (
            f"s={s:.1f} dB/ds={g:+.3e} d2B/ds2={c:+.3e} "
            f"slope_fac={slope_factor:.2f} curv_fac={curv_factor:.2f} "
            f"step={step:.3f}m Δd={delta_d:+.3f} -> d*={d_new:.3f} (anchored to d_cur={float(self.d_cur):.3f})"
        )
        return float(d_new), g, c, direction, float(rate_equiv), float(delta_d)

    # ============================================================
    # Debug publishing
    # ============================================================
    def _pub_float(self, pub, val: float):
        m = Float32()
        m.data = float(val)
        pub.publish(m)

    def _publish_debug(
        self,
        enabled: bool,
        u: float,
        v: float,
        u_star: float,
        v_star: float,
        area_px2: float,
        s: float,
        conf_left: float,
        d_cur: float,
        d_star: float,
        g: float,
        c: float,
        dt: float,
        direction: float,
        rate: float,
        delta_d: float,
    ):
        # scalar topics (rqt_plot-friendly)
        self._pub_float(self.pub_s, s)
        self._pub_float(
            self.pub_B,
            float(
                np.interp(
                    clamp(s, float(self.s_grid[0]), float(self.s_grid[-1])),
                    self.s_grid,
                    self.B_vals,
                )
            )
            if (self.s_grid is not None and self.B_vals is not None and math.isfinite(s))
            else float("nan"),
        )
        self._pub_float(self.pub_dB, g)
        self._pub_float(self.pub_d2B, c)

        # compact array (PlotJuggler-friendly)
        arr = Float32MultiArray()
        arr.data = [
            1.0 if enabled else 0.0,
            float(u),
            float(v),
            float(u_star),
            float(v_star),
            float(area_px2),
            float(s),
            float(conf_left),
            float(d_cur),
            float(d_star),
            float(g),
            float(c),
            float(dt),
            float(direction),
            float(rate),
            float(delta_d),
        ]
        self.pub_dbg.publish(arr)

    # ============================================================
    # Debug log (console)
    # ============================================================
    def _maybe_debug_log(self, now: float, u: float, v: float, u_star: float, v_star: float, d_star: float):
        if not bool(self.get_parameter("debug_enable").value):
            return

        dbg_period = float(self.get_parameter("debug_period_s").value)
        if (now - self._t_last_debug) < dbg_period:
            return
        self._t_last_debug = now

        stale_to = float(self.get_parameter("stale_timeout_s").value)

        def age(t: Optional[float]) -> str:
            return "None" if t is None else f"{(now - float(t)):.3f}s"

        feat_age = None if self._last_feature_t is None else (now - float(self._last_feature_t))
        feat_ok = (feat_age is not None) and (feat_age <= stale_to)

        ca_age = None if self._last_conf_area_t is None else (now - float(self._last_conf_area_t))
        ca_ok = (ca_age is not None) and (ca_age <= stale_to)

        d_age = None if self._last_d_cur_t is None else (now - float(self._last_d_cur_t))
        d_ok = (d_age is not None) and (d_age <= stale_to)

        self.get_logger().info(
            "\n[PLANNER DEBUG]\n"
            f" enable_pbvs            = {self.enable_pbvs}\n"
            f" feature_ok             = {feat_ok} (age={age(self._last_feature_t)})\n"
            f" conf_area_ok           = {ca_ok} (age={age(self._last_conf_area_t)})\n"
            f" d_cur_ok               = {d_ok} (age={age(self._last_d_cur_t)}) d_cur={None if self.d_cur is None else f'{self.d_cur:.3f}'}\n"
            f" last (u,v)             = ({u:.1f},{v:.1f})\n"
            f" suggested (u*,v*)      = ({u_star:.1f},{v_star:.1f})\n"
            f" d*                     = {d_star:.3f}\n"
            f" use_H_prior            = {bool(self.get_parameter('use_H_prior').value)}\n"
            f" use_B_prior            = {bool(self.get_parameter('use_B_prior').value)}\n"
            f" H_step_info            = {self._last_step_info}\n"
            f" Bs_info                = {self._last_bs_info}\n"
            f" conf_left              = {None if self.last_conf_left is None else f'{self.last_conf_left:.3f}'}\n"
            f" area_px2               = {None if self.last_area_px2 is None else f'{self.last_area_px2:.1f}'}\n"
        )

    # ============================================================
    # Main loop
    # ============================================================
    def _tick(self):
        if not self.enable_pbvs:
            return

        now = time.time()

        # dt for debug (kept + clamped); d* update no longer integrates with dt
        if self._t_last_tick is None:
            dt = 0.0
        else:
            dt = float(now - self._t_last_tick)
        self._t_last_tick = now
        dt = clamp(dt, 0.0, 0.10)

        img_w = float(self.get_parameter("img_w").value)
        img_h = float(self.get_parameter("img_h").value)

        # current feature (u,v)
        if self.last_u is None or self.last_v is None:
            u = img_w * 0.5
            v = img_h * 0.5
        else:
            u = float(self.last_u)
            v = float(self.last_v)

        # desired feature
        if bool(self.get_parameter("use_H_prior").value):
            u_star, v_star = self._desired_from_H(u, v, img_w, img_h)
        else:
            self._last_step_info = "use_H_prior=False -> center"
            u_star, v_star = img_w * 0.5, img_h * 0.5

        # publish desired feature
        pf = PointStamped()
        pf.header.stamp = self.get_clock().now().to_msg()
        pf.header.frame_id = "image"
        pf.point.x = float(u_star)
        pf.point.y = float(v_star)
        pf.point.z = 0.0
        self.pub_des_feat.publish(pf)

        # initialize if still None (enabled before first pose arrived)
        if self._last_d_star is None:
            if self.d_cur is not None and math.isfinite(self.d_cur):
                self._last_d_star = float(self.d_cur)
                self._last_bs_info = f"init d* from d_cur={self.d_cur:.3f}"
            else:
                fb = float(self.get_parameter("fallback_distance_m").value)
                self._last_d_star = fb
                self._last_bs_info = f"init d* fallback={fb:.3f}"

        d_star = float(self._last_d_star)

        # update d*
        area_px2 = float(self.last_area_px2) if (self.last_area_px2 is not None) else float("nan")
        conf_left = float(self.last_conf_left) if (self.last_conf_left is not None) else float("nan")
        s = float("nan")
        g = float("nan")
        c = float("nan")
        direction = 0.0
        rate = 0.0
        delta_d = 0.0

        if bool(self.get_parameter("use_B_prior").value) and (self.last_area_px2 is not None) and (self.last_area_px2 > 1e-6):
            s_meas = float(np.sqrt(float(self.last_area_px2)))

            # optional EMA on s to reduce noise-induced gradient flips
            if bool(self.get_parameter("use_s_ema").value):
                rho = float(self.get_parameter("s_ema_rho").value)
                if self.s_ema is None:
                    self.s_ema = s_meas
                else:
                    self.s_ema = (1.0 - rho) * float(self.s_ema) + rho * s_meas
                s = float(self.s_ema)
            else:
                s = s_meas

            d_star, g, c, direction, rate, delta_d = self._update_d_star_from_Bs(d_prev=d_star, s_curr=s, dt=dt)
        else:
            self._last_bs_info = "B disabled or missing area -> hold d*"

        # publish desired distance
        md = Float32()
        md.data = float(d_star)
        self.pub_des_dist.publish(md)

        # publish debug (topics for bag/plots)
        dcur = float(self.d_cur) if (self.d_cur is not None and math.isfinite(self.d_cur)) else float("nan")
        self._publish_debug(
            enabled=self.enable_pbvs,
            u=u,
            v=v,
            u_star=u_star,
            v_star=v_star,
            area_px2=area_px2,
            s=s,
            conf_left=conf_left,
            d_cur=dcur,
            d_star=float(d_star),
            g=g,
            c=c,
            dt=dt,
            direction=direction,
            rate=rate,
            delta_d=delta_d,
        )

        # store last
        self._last_u_star = float(u_star)
        self._last_v_star = float(v_star)
        self._last_d_star = float(d_star)

        # console debug
        self._maybe_debug_log(now, u, v, u_star, v_star, d_star)


def main():
    rclpy.init()
    node = ConfidenceGradientPlanner()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
