#!/usr/bin/env python3
import time
from collections import deque

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 (needed for 3D)

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


# ============================================================
# CONFIG
# ============================================================

# --- Topics ---
TOPIC_ROBOT_ODOM = "/omnicar/gt_odom"      # nav_msgs/Odometry
TOPIC_CONF_LEFT  = "yolo_confidence_left" # std_msgs/Float32

# --- Map bounds in world frame (Gazebo) ---
# Metti qui una "finestra" che copre la zona che vuoi osservare.
MAP_X_MIN = -10.0
MAP_X_MAX =  10.0
MAP_Y_MIN = -10.0
MAP_Y_MAX =  10.0

# --- Grid resolution ---
RESOLUTION_M = 0.20   # [m/cell] (più piccolo = più dettaglio ma più pesante)

# --- Update/plot rates ---
UPDATE_HZ = 60.0      # quanto spesso aggiornare la mappa (non serve > odom rate)
PLOT_HZ   = 2.0       # il 3D è costoso: aggiorna lento

# --- Subscriber queue depth (evita drop) ---
ODOM_DEPTH = 500
CONF_DEPTH = 200

# --- Fusion rule: MEAN or EMA ---
USE_EMA = False
EMA_ALPHA = 0.10      # usato solo se USE_EMA=True

# --- Visualization options ---
ZLIM = (0.0, 1.0)     # conf in [0,1]
PLOT_STRIDE = 2       # >1 per alleggerire plot_surface
TRAJ_LEN = 2000       # trail robot mostrato sulla heatmap


# ============================================================
# HELPERS
# ============================================================
def clamp_int(v: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, v))


# ============================================================
# NODE
# ============================================================
class Confidence3DMap(Node):
    """
    Costruisce una mappa C(x,y) della confidence YOLO left.
    Ogni cella accumula la conf osservata quando il robot si trova in quella posizione (x,y).

    - Modalità default: media (sum/count).
    - Opzionale: EMA per cella (USE_EMA=True).
    """

    def __init__(self):
        super().__init__("confidence_3d_map")

        # Grid size
        self.nx = int(np.ceil((MAP_X_MAX - MAP_X_MIN) / RESOLUTION_M))
        self.ny = int(np.ceil((MAP_Y_MAX - MAP_Y_MIN) / RESOLUTION_M))

        # Accumulators
        self.sum_map = np.zeros((self.ny, self.nx), dtype=np.float32)
        self.cnt_map = np.zeros((self.ny, self.nx), dtype=np.int32)

        # EMA map (optional)
        self.ema_map = np.zeros((self.ny, self.nx), dtype=np.float32)
        self.ema_init = np.zeros((self.ny, self.nx), dtype=np.bool_)  # per sapere se la cella è stata vista

        # Latest measurements
        self.robot_xy = None  # (x,y)
        self.conf_left = None

        # Trajectory (for 2D)
        self.traj = deque(maxlen=TRAJ_LEN)

        # Time bookkeeping
        self.last_plot_t = 0.0

        # Subscribers
        self.create_subscription(Odometry, TOPIC_ROBOT_ODOM, self.cb_odom, ODOM_DEPTH)
        self.create_subscription(Float32,  TOPIC_CONF_LEFT, self.cb_conf, CONF_DEPTH)

        # Plot setup
        plt.ion()
        self.fig = plt.figure(figsize=(14, 7))

        # 3D surface
        self.ax3d = self.fig.add_subplot(1, 2, 1, projection="3d")
        self.ax3d.set_title("Confidence map C(x,y) — 3D surface")
        self.ax3d.set_xlabel("x [m]")
        self.ax3d.set_ylabel("y [m]")
        self.ax3d.set_zlabel("confidence")
        self.ax3d.set_zlim(ZLIM[0], ZLIM[1])

        # 2D heatmap (supporto visivo)
        self.ax2d = self.fig.add_subplot(1, 2, 2)
        self.ax2d.set_title("Confidence map C(x,y) — 2D heatmap")
        self.ax2d.set_xlabel("x [m]")
        self.ax2d.set_ylabel("y [m]")
        self.ax2d.set_aspect("equal", adjustable="box")

        self.im2d = self.ax2d.imshow(
            np.zeros((self.ny, self.nx), dtype=np.float32),
            origin="lower",
            extent=[MAP_X_MIN, MAP_X_MAX, MAP_Y_MIN, MAP_Y_MAX],
            aspect="auto",
        )
        self.tr_line, = self.ax2d.plot([], [], "-", linewidth=1, label="robot trail")
        self.pt_robot, = self.ax2d.plot([], [], "bo", label="robot")

        self.ax2d.legend(loc="best")
        self.fig.tight_layout()
        plt.show(block=False)

        # Timers
        self.create_timer(1.0 / UPDATE_HZ, self.update_map)
        self.create_timer(1.0 / PLOT_HZ, self.update_plot)

        self.get_logger().info(
            f"Confidence3DMap started. Grid={self.nx}x{self.ny}, res={RESOLUTION_M}m, bounds=({MAP_X_MIN},{MAP_X_MAX})x({MAP_Y_MIN},{MAP_Y_MAX})"
        )

    # --------------------------
    # Callbacks
    # --------------------------
    def cb_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.robot_xy = (float(p.x), float(p.y))
        self.traj.append(self.robot_xy)

    def cb_conf(self, msg: Float32):
        self.conf_left = float(msg.data)

    # --------------------------
    # Map update
    # --------------------------
    def world_to_grid(self, x: float, y: float):
        ix = int(np.floor((x - MAP_X_MIN) / RESOLUTION_M))
        iy = int(np.floor((y - MAP_Y_MIN) / RESOLUTION_M))
        if ix < 0 or ix >= self.nx or iy < 0 or iy >= self.ny:
            return None
        return ix, iy

    def update_map(self):
        if self.robot_xy is None or self.conf_left is None:
            return

        x, y = self.robot_xy
        c = float(self.conf_left)

        idx = self.world_to_grid(x, y)
        if idx is None:
            return

        ix, iy = idx

        if USE_EMA:
            if not self.ema_init[iy, ix]:
                self.ema_map[iy, ix] = c
                self.ema_init[iy, ix] = True
            else:
                self.ema_map[iy, ix] = (1.0 - EMA_ALPHA) * self.ema_map[iy, ix] + EMA_ALPHA * c
        else:
            self.sum_map[iy, ix] += c
            self.cnt_map[iy, ix] += 1

    # --------------------------
    # Plot update
    # --------------------------
    def get_c_map(self):
        if USE_EMA:
            c_map = self.ema_map.copy()
            # maschera celle mai viste
            c_map[~self.ema_init] = np.nan
            return c_map

        # mean map
        c_map = np.full((self.ny, self.nx), np.nan, dtype=np.float32)
        mask = self.cnt_map > 0
        c_map[mask] = self.sum_map[mask] / np.maximum(self.cnt_map[mask], 1)
        return c_map

    def update_plot(self):
        c_map = self.get_c_map()

        # Prepare meshgrid (cell centers)
        xs = MAP_X_MIN + (np.arange(self.nx) + 0.5) * RESOLUTION_M
        ys = MAP_Y_MIN + (np.arange(self.ny) + 0.5) * RESOLUTION_M
        X, Y = np.meshgrid(xs, ys)

        # 3D surface: clear and redraw (simplest & robust)
        self.ax3d.cla()
        self.ax3d.set_title("Confidence map C(x,y) — 3D surface")
        self.ax3d.set_xlabel("x [m]")
        self.ax3d.set_ylabel("y [m]")
        self.ax3d.set_zlabel("confidence")
        self.ax3d.set_zlim(ZLIM[0], ZLIM[1])

        Z = np.ma.masked_invalid(c_map)

        # Downsample for speed
        s = max(1, int(PLOT_STRIDE))
        self.ax3d.plot_surface(
            X[::s, ::s],
            Y[::s, ::s],
            Z[::s, ::s],
            rstride=1,
            cstride=1,
            linewidth=0,
            antialiased=False,
        )

        # 2D heatmap update
        show_map = c_map.copy()
        show_map = np.nan_to_num(show_map, nan=0.0)
        self.im2d.set_data(show_map)
        self.im2d.set_clim(0.0, 1.0)

        # robot trail + point
        if len(self.traj) >= 2:
            tx, ty = zip(*self.traj)
            self.tr_line.set_data(tx, ty)
        if self.robot_xy is not None:
            self.pt_robot.set_data(self.robot_xy[0], self.robot_xy[1])

        # Refresh
        self.fig.canvas.draw()
        self.fig.canvas.flush_events()
        plt.pause(0.001)


def main(args=None):
    rclpy.init(args=args)
    node = Confidence3DMap()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
