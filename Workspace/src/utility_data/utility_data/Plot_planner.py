#!/usr/bin/env python3

import math
import time
import threading
from collections import deque
from typing import Optional, Tuple

import numpy as np
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from geometry_msgs.msg import PointStamped, Vector3Stamped, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Float32MultiArray


# ============================================================
# CONFIG
# ============================================================
# NOTE: these paths are only used to load FALLBACK priors for the plots.
H_PATH = "/home/matths/Desktop/dati_esperimenti/Scripts/prior_heatmap_outputs/H_gaussian.npy"
B_PRIOR_PATH = "/home/matths/Desktop/dati_esperimenti/prior_B_sqrtarea_outputs.npz"

IMG_W, IMG_H = 1920, 1080
GRID_W, GRID_H = 80, 10

PLOT_HZ = 20.0
QUIVER_SCALE = 20.0

TOPIC_CONF_LEFT  = "/yolo_confidence_left"
TOPIC_CONF_RIGHT = "/planner/conf_right"
TOPIC_CONF_FUSED = "/planner/conf_fused"

# PointStamped: point.x = area_px, point.y = conf
TOPIC_CONF_AREA  = "/yolo_conf_area"

TOPIC_H_CURRENT  = "/planner/H_current"
TOPIC_B_CURRENT  = "/planner/B_current"   # new
TOPIC_B_COMPAT   = "/planner/G_current"   # compat: planner may mirror B_current here

TOPIC_ROBOT_ODOM = "/omnicar/gt_odom"

# Distance + gradient used for distance update
TOPIC_DSTAR      = "/ibvs/desired_distance"
TOPIC_DB_RAW     = "/planner/dB_ds"        # raw dB/ds (published by planner)
TOPIC_DB_EFF     = "/planner/dG_dd"        # compat: effective grad used (dB/ds_eff)

TARGET_X = 5.0
TARGET_Y = 2.0

TRAIL_LEN = 5000
WORLD_TRAIL_LEN = 20000

CONF_HIST_LEN = 50000
DIST_HIST_LEN = 50000
XY_HIST_LEN   = 50000
AREA_HIST_LEN = 50000

# --- confidence vs distance scatter buffering ---
CONF_DIST_HIST_LEN = 50000
CONF_SOURCE_FOR_DIST = "fused"   # "fused" or "left"
MAX_PAIR_DT = 0.20               # seconds


# ============================================================
# QoS
# ============================================================
def make_best_effort_qos(depth: int) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


# ============================================================
# Prior loader: B(s)
# ============================================================
def load_prior_B(path: str) -> Tuple[np.ndarray, np.ndarray]:
    """Load s_grid and B from:
      - .npz: keys: s_grid + (B_prior_final | B_curve_unimodal | B_curve | B_safe | B_final)
      - .npy: Nx2, columns [s_grid, B]
    """
    try:
        if path.lower().endswith(".npy"):
            arr = np.load(path).astype(np.float32)
            if arr.ndim != 2 or arr.shape[1] < 2:
                raise RuntimeError("NPY must be Nx2 with columns [s_grid, B]")
            s_grid = arr[:, 0].astype(np.float32)
            B = arr[:, 1].astype(np.float32)
        else:
            data = np.load(path, allow_pickle=True)
            if "s_grid" not in data:
                raise KeyError("NPZ without s_grid")
            s_grid = data["s_grid"].astype(np.float32)

            if "B_prior_final" in data:
                B = data["B_prior_final"].astype(np.float32)
            elif "B_curve_unimodal" in data:
                B = data["B_curve_unimodal"].astype(np.float32)
            elif "B_curve" in data:
                B = data["B_curve"].astype(np.float32)
            elif "B_safe" in data:
                B = data["B_safe"].astype(np.float32)
            elif "B_final" in data:
                B = data["B_final"].astype(np.float32)
            else:
                raise KeyError(f"NPZ without B keys (keys={list(data.keys())})")

        if s_grid.ndim != 1 or B.ndim != 1 or len(s_grid) != len(B):
            raise RuntimeError("Invalid shapes for s_grid/B")

        idx = np.argsort(s_grid)
        s_grid = s_grid[idx]
        B = B[idx]
        return s_grid, B

    except Exception:
        # fallback unimodal curve
        s_grid = np.linspace(20.0, 800.0, 200).astype(np.float32)
        rise = 1.0 / (1.0 + np.exp(-0.03 * (s_grid - 120.0)))
        fall = 1.0 / (1.0 + np.exp(+0.02 * (s_grid - 520.0)))
        B = (rise * fall).astype(np.float32)
        return s_grid, B


# ============================================================
# NODE (record all incoming samples)
# ============================================================
class PlotDataRecorder(Node):
    def __init__(self):
        super().__init__("planner_plot_bs")

        # ---- fallback priors (for plots) ----
        self.H_fallback = np.load(H_PATH).astype(np.float32)
        if self.H_fallback.shape != (GRID_H, GRID_W):
            self.H_fallback = self.H_fallback[:GRID_H, :GRID_W]

        self.s_grid, self.B_fallback = load_prior_B(B_PRIOR_PATH)

        # ---- shared state ----
        self.lock = threading.Lock()
        self.t0: Optional[float] = None

        self.H_current = self.H_fallback.copy()
        self.B_current = self.B_fallback.copy()

        self.grad_uv: Optional[Tuple[float, float]] = None
        self.trail = deque(maxlen=TRAIL_LEN)

        # distance series
        self.d_cur_series = deque(maxlen=DIST_HIST_LEN)    # (t, d)
        self.d_star_series = deque(maxlen=DIST_HIST_LEN)   # (t, d*)
        self.db_eff_series = deque(maxlen=DIST_HIST_LEN)   # (t, dB/ds_eff)
        self.db_raw_series = deque(maxlen=DIST_HIST_LEN)   # (t, dB/ds_raw)

        self.d_cur: Optional[float] = None
        self.d_star: Optional[float] = None

        # current s = sqrt(area)
        self.s_cur: Optional[float] = None

        # confidence time series
        self.conf_left_series = deque(maxlen=CONF_HIST_LEN)
        self.conf_right_series = deque(maxlen=CONF_HIST_LEN)
        self.conf_fused_series = deque(maxlen=CONF_HIST_LEN)

        self.last_conf_left: Optional[Tuple[float, float]] = None
        self.last_conf_fused: Optional[Tuple[float, float]] = None

        # area-confidence samples
        self.area_conf_series = deque(maxlen=AREA_HIST_LEN)  # (t, area_px, conf)

        # confidence vs distance paired samples
        self.conf_dist_series = deque(maxlen=CONF_DIST_HIST_LEN)  # (d, conf)

        # world / odom
        self.target_xy = (float(TARGET_X), float(TARGET_Y))
        self.robot_xy: Optional[Tuple[float, float]] = None
        self.robot_traj = deque(maxlen=WORLD_TRAIL_LEN)
        self.xy_x_series = deque(maxlen=XY_HIST_LEN)
        self.xy_y_series = deque(maxlen=XY_HIST_LEN)
        self.world_min_x = None
        self.world_max_x = None
        self.world_min_y = None
        self.world_max_y = None

        # ---- ROS I/O ----
        qos10 = make_best_effort_qos(10)
        qos_big = make_best_effort_qos(1000)

        self.create_subscription(PointStamped, "/yolo_feature", self.cb_feature, qos10)
        self.create_subscription(Vector3Stamped, "/planner/grad_h", self.cb_grad, qos10)
        self.create_subscription(PoseStamped, "/yolo_pose_cam", self.cb_pose, qos10)
        self.create_subscription(Float32, TOPIC_DSTAR, self.cb_dstar, qos10)

        # gradients
        self.create_subscription(Float32, TOPIC_DB_EFF, self.cb_db_eff, qos10)
        self.create_subscription(Float32, TOPIC_DB_RAW, self.cb_db_raw, qos10)

        # confidence
        self.create_subscription(Float32, TOPIC_CONF_LEFT, self.cb_conf_left, qos_big)
        self.create_subscription(Float32, TOPIC_CONF_RIGHT, self.cb_conf_right, qos_big)
        self.create_subscription(Float32, TOPIC_CONF_FUSED, self.cb_conf_fused, qos_big)

        # area/conf
        self.create_subscription(PointStamped, TOPIC_CONF_AREA, self.cb_conf_area, qos_big)

        # maps
        self.create_subscription(Float32MultiArray, TOPIC_H_CURRENT, self.cb_h_current, qos10)
        self.create_subscription(Float32MultiArray, TOPIC_B_CURRENT, self.cb_b_current, qos10)
        # optional compat
        self.create_subscription(Float32MultiArray, TOPIC_B_COMPAT, self.cb_b_compat, qos10)

        # odom
        self.create_subscription(Odometry, TOPIC_ROBOT_ODOM, self.cb_robot_odom, qos_big)

        self.get_logger().info(
            "PlotDataRecorder (B(s) version) started.\n"
            f"  B prior path: {B_PRIOR_PATH}\n"
            f"  /planner/B_current: {TOPIC_B_CURRENT} (Float32MultiArray)\n"
            f"  /planner/dB_ds raw: {TOPIC_DB_RAW} (Float32)\n"
            f"  /planner/dG_dd eff: {TOPIC_DB_EFF} (Float32, compat dB/ds_eff)\n"
            f"  conf_area: {TOPIC_CONF_AREA} (PointStamped: x=area_px, y=conf)\n"
            f"  conf-vs-dist pairing: source='{CONF_SOURCE_FOR_DIST}', MAX_PAIR_DT={MAX_PAIR_DT:.3f}s\n"
        )

    # -----------------
    # time base
    # -----------------
    def _now_t(self) -> float:
        now = time.time()
        if self.t0 is None:
            self.t0 = now
        return now - self.t0

    def _get_conf_for_pairing_locked(self) -> Optional[Tuple[float, float]]:
        if CONF_SOURCE_FOR_DIST == "left":
            return self.last_conf_left
        return self.last_conf_fused

    # -----------------
    # callbacks
    # -----------------
    def cb_feature(self, msg: PointStamped):
        u = float(msg.point.x)
        v = float(msg.point.y)
        gx = int((u / (IMG_W - 1)) * (GRID_W - 1))
        gy = int((v / (IMG_H - 1)) * (GRID_H - 1))
        gx = max(0, min(GRID_W - 1, gx))
        gy = max(0, min(GRID_H - 1, gy))
        with self.lock:
            self.trail.append((gx, gy))

    def cb_grad(self, msg: Vector3Stamped):
        with self.lock:
            self.grad_uv = (float(msg.vector.x), float(msg.vector.y))

    def cb_pose(self, msg: PoseStamped):
        p = msg.pose.position
        d = float((p.x ** 2 + p.y ** 2 + p.z ** 2) ** 0.5)
        t = self._now_t()
        with self.lock:
            self.d_cur = d
            self.d_cur_series.append((t, d))

            # pair distance with confidence for scatter
            conf_sample = self._get_conf_for_pairing_locked()
            if conf_sample is not None:
                tc, c = conf_sample
                if abs(t - tc) <= MAX_PAIR_DT:
                    if self.conf_dist_series:
                        d0, c0 = self.conf_dist_series[-1]
                        if abs(d - d0) < 1e-12 and abs(c - c0) < 1e-12:
                            return
                    self.conf_dist_series.append((d, c))

    def cb_dstar(self, msg: Float32):
        dstar = float(msg.data)
        t = self._now_t()
        with self.lock:
            self.d_star = dstar
            self.d_star_series.append((t, dstar))

    def cb_db_eff(self, msg: Float32):
        # compat topic name: /planner/dG_dd, but value is dB/ds_eff
        t = self._now_t()
        with self.lock:
            self.db_eff_series.append((t, float(msg.data)))

    def cb_db_raw(self, msg: Float32):
        t = self._now_t()
        with self.lock:
            self.db_raw_series.append((t, float(msg.data)))

    def cb_h_current(self, msg: Float32MultiArray):
        arr = np.asarray(msg.data, dtype=np.float32)
        need = GRID_W * GRID_H
        with self.lock:
            if arr.size >= need:
                self.H_current = arr[:need].reshape((GRID_H, GRID_W))
            elif arr.size > 0:
                a2 = np.pad(arr, (0, need - arr.size), mode="edge")
                self.H_current = a2.reshape((GRID_H, GRID_W))

    def _update_B_from_vec_locked(self, vec: np.ndarray):
        vec = np.asarray(vec, dtype=np.float32).flatten()
        need = int(self.s_grid.size)
        if vec.size >= need:
            self.B_current = vec[:need].copy()
        elif vec.size > 0:
            self.B_current = np.pad(vec, (0, need - vec.size), mode="edge")

    def cb_b_current(self, msg: Float32MultiArray):
        with self.lock:
            self._update_B_from_vec_locked(np.asarray(msg.data, dtype=np.float32))

    def cb_b_compat(self, msg: Float32MultiArray):
        # optional fallback if /planner/B_current is not connected
        with self.lock:
            if (self.B_current is None) or (self.B_current.size == 0):
                self._update_B_from_vec_locked(np.asarray(msg.data, dtype=np.float32))

    def cb_conf_left(self, msg: Float32):
        t = self._now_t()
        c = float(msg.data)
        with self.lock:
            self.conf_left_series.append((t, c))
            self.last_conf_left = (t, c)

    def cb_conf_right(self, msg: Float32):
        t = self._now_t()
        with self.lock:
            self.conf_right_series.append((t, float(msg.data)))

    def cb_conf_fused(self, msg: Float32):
        t = self._now_t()
        c = float(msg.data)
        with self.lock:
            self.conf_fused_series.append((t, c))
            self.last_conf_fused = (t, c)

    def cb_conf_area(self, msg: PointStamped):
        area_px = float(msg.point.x)
        conf = float(msg.point.y)
        if area_px <= 0.0 or (not math.isfinite(area_px)):
            return
        t = self._now_t()
        s = float(math.sqrt(max(0.0, area_px)))
        with self.lock:
            self.s_cur = s
            self.area_conf_series.append((t, area_px, conf))

    def cb_robot_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        x = float(p.x)
        y = float(p.y)
        t = self._now_t()

        tx, ty = self.target_xy
        xmin = min(x, tx)
        xmax = max(x, tx)
        ymin = min(y, ty)
        ymax = max(y, ty)

        with self.lock:
            self.robot_xy = (x, y)
            self.robot_traj.append((x, y))
            self.xy_x_series.append((t, x))
            self.xy_y_series.append((t, y))

            if self.world_min_x is None:
                self.world_min_x, self.world_max_x = xmin, xmax
                self.world_min_y, self.world_max_y = ymin, ymax
            else:
                self.world_min_x = min(self.world_min_x, xmin)
                self.world_max_x = max(self.world_max_x, xmax)
                self.world_min_y = min(self.world_min_y, ymin)
                self.world_max_y = max(self.world_max_y, ymax)


# ============================================================
# Helpers
# ============================================================
def _split_series(series):
    if not series:
        return [], []
    tt, yy = zip(*series)
    return list(tt), list(yy)


def _split_area_conf_sqrt(series):
    if not series:
        return [], []
    _, aa, cc = zip(*series)
    aa = np.asarray(aa, dtype=np.float32)
    cc = np.asarray(cc, dtype=np.float32)
    aa = np.maximum(aa, 0.0)
    return np.sqrt(aa).tolist(), cc.tolist()


def _autoscale_xy(ax, x, y, pad_frac=0.05):
    if not x or not y:
        return
    xmin, xmax = float(min(x)), float(max(x))
    ymin, ymax = float(min(y)), float(max(y))
    if abs(xmax - xmin) < 1e-9:
        xmax = xmin + 1.0
    if abs(ymax - ymin) < 1e-9:
        ymax = ymin + 1.0
    padx = pad_frac * (xmax - xmin)
    pady = pad_frac * (ymax - ymin)
    ax.set_xlim(xmin - padx, xmax + padx)
    ax.set_ylim(ymin - pady, ymax + pady)


# ============================================================
# Plot loop
# ============================================================
def run_plot_loop(node: PlotDataRecorder):
    plt.ion()

    # --------------------------
    # FIG 1: main dashboard
    # --------------------------
    fig = plt.figure(figsize=(18, 14))
    gs = fig.add_gridspec(4, 2, height_ratios=[1.1, 1.0, 1.0, 0.9])

    ax_h = fig.add_subplot(gs[0, 0])
    ax_d = fig.add_subplot(gs[0, 1])
    ax_b = fig.add_subplot(gs[1, 0])
    ax_c = fig.add_subplot(gs[1, 1])
    ax_w = fig.add_subplot(gs[2, 0])
    ax_xt = fig.add_subplot(gs[3, 0])
    ax_yt = fig.add_subplot(gs[3, 1])
    ax_blank = fig.add_subplot(gs[2, 1])
    ax_blank.axis("off")

    with node.lock:
        H0 = node.H_current.copy()
        s_grid = node.s_grid.copy()
        B0 = node.B_current.copy()

    # H heatmap
    im = ax_h.imshow(H0, origin="lower", aspect="auto", cmap="inferno")
    pt, = ax_h.plot([], [], "ro", markersize=6)
    tr, = ax_h.plot([], [], "r-", linewidth=1)
    arrow = None
    ax_h.set_title("H_current(u,v) + trail + ∇H")
    ax_h.set_xlabel("u (grid)")
    ax_h.set_ylabel("v (grid)")

    # Distance vs time
    line_d, = ax_d.plot([], [], "b-", label="d(t) [pose]")
    line_dstar, = ax_d.plot([], [], "g--", label="d*(t) [desired]")
    ax_d.set_xlabel("time [s]")
    ax_d.set_ylabel("distance [m]")
    ax_d.legend(loc="upper right")

    ax_dg = ax_d.twinx()
    line_db_eff, = ax_dg.plot([], [], "r-", alpha=0.7, label="dB/ds_eff (compat /planner/dG_dd)")
    line_db_raw, = ax_dg.plot([], [], "m--", alpha=0.6, label="dB/ds raw (/planner/dB_ds)")
    ax_dg.set_ylabel("dB/ds")
    ax_dg.legend(loc="lower right")

    # B(s)
    line_B, = ax_b.plot(s_grid, B0, "k-", label="B_current(s)")
    pt_scur, = ax_b.plot([], [], "bo", label="s_cur = √area")
    pt_speak, = ax_b.plot([], [], "go", label="argmax B")
    ax_b.set_xlabel("s = √area [√px]")
    ax_b.set_ylabel("B(s)")
    ax_b.set_title("B(s) curve")
    ax_b.legend(loc="best")

    # Confidence vs time
    line_cl, = ax_c.plot([], [], label="conf_left")
    line_cr, = ax_c.plot([], [], label="conf_right")
    line_cf, = ax_c.plot([], [], label="conf_fused")
    ax_c.set_xlabel("time [s]")
    ax_c.set_ylabel("confidence")
    ax_c.set_ylim(0.0, 1.05)
    ax_c.legend(loc="best")
    ax_c.set_title("Confidence vs time")

    # World XY
    ax_w.set_title("Robot XY (world) + target")
    ax_w.set_xlabel("x [m]")
    ax_w.set_ylabel("y [m]")
    ax_w.set_aspect("equal", adjustable="box")
    line_traj, = ax_w.plot([], [], "-", linewidth=1, label="robot trail")
    pt_robot, = ax_w.plot([], [], "bo", label="robot")
    pt_target, = ax_w.plot(node.target_xy[0], node.target_xy[1], "rx", markersize=10, label="target")
    ax_w.legend(loc="best")

    # x(t)
    ax_xt.set_title("x(t)")
    ax_xt.set_xlabel("time [s]")
    ax_xt.set_ylabel("x [m]")
    line_xt, = ax_xt.plot([], [], "-")

    # y(t)
    ax_yt.set_title("y(t)")
    ax_yt.set_xlabel("time [s]")
    ax_yt.set_ylabel("y [m]")
    line_yt, = ax_yt.plot([], [], "-")

    fig.tight_layout()
    plt.show(block=False)

    # --------------------------
    # FIG 2: conf vs sqrt(area)
    # --------------------------
    fig_ac, ax_ac = plt.subplots(figsize=(8, 6))
    ax_ac.set_title("BBox confidence vs √area  (PointStamped: x=area_px, y=conf)")
    ax_ac.set_xlabel("√area [√px]")
    ax_ac.set_ylabel("confidence")
    ax_ac.set_ylim(0.0, 1.05)
    sc_ac, = ax_ac.plot([], [], ".", markersize=3)
    fig_ac.tight_layout()
    plt.show(block=False)

    # --------------------------
    # FIG 3: conf vs distance
    # --------------------------
    fig_cd, ax_cd = plt.subplots(figsize=(8, 6))
    ax_cd.set_title(f"Confidence vs distance ({CONF_SOURCE_FOR_DIST})")
    ax_cd.set_xlabel("distance d [m]")
    ax_cd.set_ylabel("confidence")
    ax_cd.set_ylim(0.0, 1.05)
    sc_cd, = ax_cd.plot([], [], ".", markersize=3)
    fig_cd.tight_layout()
    plt.show(block=False)

    dt = 1.0 / max(1e-6, float(PLOT_HZ))
    last = time.time()

    while rclpy.ok():
        now = time.time()
        if now - last < dt:
            plt.pause(0.001)
            continue
        last = now

        with node.lock:
            H = node.H_current.copy()
            B = node.B_current.copy()
            s_grid = node.s_grid.copy()
            s_cur = node.s_cur

            grad = node.grad_uv
            trail = list(node.trail)

            d_cur = node.d_cur
            d_star = node.d_star

            d_t, d_y = _split_series(node.d_cur_series)
            ds_t, ds_y = _split_series(node.d_star_series)
            dbe_t, dbe_y = _split_series(node.db_eff_series)
            dbr_t, dbr_y = _split_series(node.db_raw_series)

            cl_t, cl_y = _split_series(node.conf_left_series)
            cr_t, cr_y = _split_series(node.conf_right_series)
            cf_t, cf_y = _split_series(node.conf_fused_series)

            traj = list(node.robot_traj)
            x_t, x_y = _split_series(node.xy_x_series)
            y_t, y_y = _split_series(node.xy_y_series)

            wminx, wmaxx = node.world_min_x, node.world_max_x
            wminy, wmaxy = node.world_min_y, node.world_max_y

            sqrt_a, a_conf = _split_area_conf_sqrt(node.area_conf_series)

            if node.conf_dist_series:
                dd, cc = zip(*node.conf_dist_series)
                dd = list(dd)
                cc = list(cc)
            else:
                dd, cc = [], []

        # H heatmap
        im.set_data(H)
        im.set_clim(float(np.min(H)), float(np.max(H) + 1e-12))

        if trail:
            gx, gy = trail[-1]
            pt.set_data(gx, gy)
            if len(trail) > 1:
                xs, ys = zip(*trail)
                tr.set_data(xs, ys)
            else:
                tr.set_data([], [])

            if arrow is not None:
                try:
                    arrow.remove()
                except Exception:
                    pass
                arrow = None

            if grad is not None:
                du, dv = grad
                arrow = ax_h.arrow(
                    gx,
                    gy,
                    du * QUIVER_SCALE,
                    dv * QUIVER_SCALE,
                    color="cyan",
                    width=0.3,
                    head_width=2.5,
                )
        else:
            pt.set_data([], [])
            tr.set_data([], [])

        # distance vs time + grads
        line_d.set_data(d_t, d_y) if len(d_t) > 1 else line_d.set_data([], [])
        line_dstar.set_data(ds_t, ds_y) if len(ds_t) > 1 else line_dstar.set_data([], [])
        line_db_eff.set_data(dbe_t, dbe_y) if len(dbe_t) > 1 else line_db_eff.set_data([], [])
        line_db_raw.set_data(dbr_t, dbr_y) if len(dbr_t) > 1 else line_db_raw.set_data([], [])

        all_t = []
        all_y = []
        if d_t:
            all_t += d_t
            all_y += d_y
        if ds_t:
            all_t += ds_t
            all_y += ds_y
        if all_t and all_y:
            _autoscale_xy(ax_d, all_t, all_y)

        if dbe_t and dbe_y:
            _autoscale_xy(ax_dg, dbe_t, dbe_y)
        elif dbr_t and dbr_y:
            _autoscale_xy(ax_dg, dbr_t, dbr_y)

        # B(s)
        if B.size != s_grid.size:
            # defensive: align for plotting
            if B.size > s_grid.size:
                Bp = B[: s_grid.size]
            elif B.size > 0:
                Bp = np.pad(B, (0, s_grid.size - B.size), mode="edge")
            else:
                Bp = np.zeros_like(s_grid)
        else:
            Bp = B

        line_B.set_data(s_grid, Bp)

        # mark s_cur on the curve
        if s_cur is not None and s_grid.size > 0:
            s_cl = float(np.clip(s_cur, float(s_grid[0]), float(s_grid[-1])))
            b_at = float(np.interp(s_cl, s_grid, Bp))
            pt_scur.set_data(s_cl, b_at)
        else:
            pt_scur.set_data([], [])

        # mark peak
        if s_grid.size > 0:
            k = int(np.argmax(Bp))
            pt_speak.set_data(float(s_grid[k]), float(Bp[k]))
        else:
            pt_speak.set_data([], [])

        ax_b.relim()
        ax_b.autoscale_view()

        # confidence vs time
        line_cl.set_data(cl_t, cl_y) if len(cl_t) > 1 else line_cl.set_data([], [])
        line_cr.set_data(cr_t, cr_y) if len(cr_t) > 1 else line_cr.set_data([], [])
        line_cf.set_data(cf_t, cf_y) if len(cf_t) > 1 else line_cf.set_data([], [])
        ax_c.set_ylim(0.0, 1.05)
        t_candidates = []
        if cl_t:
            t_candidates += [min(cl_t), max(cl_t)]
        if cr_t:
            t_candidates += [min(cr_t), max(cr_t)]
        if cf_t:
            t_candidates += [min(cf_t), max(cf_t)]
        if t_candidates:
            ax_c.set_xlim(min(t_candidates), max(t_candidates))

        # world XY
        if traj:
            xs, ys = zip(*traj)
            line_traj.set_data(xs, ys)
            pt_robot.set_data(xs[-1], ys[-1])
        else:
            line_traj.set_data([], [])
            pt_robot.set_data([], [])
        pt_target.set_data(node.target_xy[0], node.target_xy[1])

        if wminx is not None:
            pad = 0.5
            xmin = wminx - pad
            xmax = wmaxx + pad
            ymin = wminy - pad
            ymax = wmaxy + pad
            if abs(xmax - xmin) < 1e-6:
                xmax = xmin + 1.0
            if abs(ymax - ymin) < 1e-6:
                ymax = ymin + 1.0
            ax_w.set_xlim(xmin, xmax)
            ax_w.set_ylim(ymin, ymax)

        # x(t), y(t)
        if len(x_t) > 1:
            line_xt.set_data(x_t, x_y)
            _autoscale_xy(ax_xt, x_t, x_y)
        else:
            line_xt.set_data([], [])

        if len(y_t) > 1:
            line_yt.set_data(y_t, y_y)
            _autoscale_xy(ax_yt, y_t, y_y)
        else:
            line_yt.set_data([], [])

        # FIG2: conf vs sqrt(area)
        if len(sqrt_a) > 1:
            sc_ac.set_data(sqrt_a, a_conf)
            ax_ac.relim()
            ax_ac.autoscale_view()
            ax_ac.set_ylim(0.0, 1.05)
        else:
            sc_ac.set_data([], [])

        # FIG3: conf vs distance
        if len(dd) > 1:
            sc_cd.set_data(dd, cc)
            ax_cd.relim()
            ax_cd.autoscale_view()
            ax_cd.set_ylim(0.0, 1.05)
        else:
            sc_cd.set_data([], [])

        # refresh
        fig.canvas.draw_idle()
        fig.canvas.flush_events()
        fig_ac.canvas.draw_idle()
        fig_ac.canvas.flush_events()
        fig_cd.canvas.draw_idle()
        fig_cd.canvas.flush_events()

        plt.pause(0.001)


def main(args=None):
    rclpy.init(args=args)

    node = PlotDataRecorder()

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        run_plot_loop(node)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
