#!/usr/bin/env python3
import time
import math
from enum import Enum
from dataclasses import dataclass
from typing import Optional, Tuple, List

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from std_msgs.msg import Bool, String, Float32MultiArray
from geometry_msgs.msg import PoseStamped


class Mode(str, Enum):
    MAIN = "MAIN_PATH"
    INSPECTION = "INSPECTION"


@dataclass
class SwitchPlan:
    # Two-phase switch to avoid cmd conflict:
    # phase A: disable current controller
    # phase B: after delay, enable next controller
    active: bool = False
    start_t: float = 0.0
    next_mode: Mode = Mode.MAIN
    phase: int = 0  # 0 idle, 1 phaseA done waiting, 2 phaseB done


class MissionManager(Node):
    """
    FSM MAIN_PATH <-> INSPECTION with:
      - gated controllers: /mission_manager/enable_path_follower , /mission_manager/enable_pbvs
      - entry via /yolo_detected + (optional) pose freshness
      - exit via /mission_manager/investigation_done or timeout
      - optional redundancy check using /yolo_pose(map) and an internal POI memory

    Added rosbag-friendly debug topics:
      - /mission_manager/event (String): sparse, human-readable events (switches, blocks, redundancy decisions)
      - /mission_manager/debug (Float32MultiArray): compact numeric state for plots/PlotJuggler

    /mission_manager/debug layout:
      [t_now,
       mode_id(0=MAIN,1=INSPECTION),
       switch_active(0/1), switch_phase,
       detected(0/1), detected_consec,
       pose_age_s, pose_ok_enter(0/1),
       pose_map_age_s, pose_map_fresh(0/1),
       done_latched(0/1),
       insp_elapsed_s,
       cooldown_remaining_s,
       poi_mem_size,
       insp_samples_size,
       last_redund_dist_m,
       last_redund_idx,
       last_redund_block(0/1)]
    """

    def __init__(self):
        super().__init__("mission_manager")

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.VOLATILE

        # -----------------------------
        # Parameters (FSM)
        # -----------------------------
        self.declare_parameter("rate_hz", 20.0)

        # Trigger INSPECTION when:
        # - yolo_detected True for N consecutive samples
        # - yolo_pose_cam fresh (optional)
        self.declare_parameter("enter_detect_required", 5)
        self.declare_parameter("pose_stale_timeout_s", 0.25)
        self.declare_parameter("require_pose_for_enter", True)

        # Entry requires at least one yolo_pose_cam received within this max age (seconds).
        # This is intentionally looser than pose_stale_timeout_s.
        self.declare_parameter("pose_required_max_age_s", 10.0)

        # If True: when POI memory is active, block entry if /yolo_pose(map) is not available (cannot redundancy-check).
        # If False: allow entry even without /yolo_pose(map), skipping redundancy check.
        self.declare_parameter("redundancy_strict_entry", True)

        # Switch delay to avoid conflicts on /controlled_vel
        self.declare_parameter("switch_delay_s", 0.20)

        # INSPECTION exit policy:
        self.declare_parameter("inspection_min_duration_s", 0.50)
        self.declare_parameter("inspection_max_duration_s", 20.0)

        # Cooldown to avoid re-entering INSPECTION immediately
        self.declare_parameter("reenter_cooldown_s", 2.0)

        # -----------------------------
        # Redundancy parameters
        # -----------------------------
        self.declare_parameter("redundancy_enable", True)
        self.declare_parameter("redundancy_radius_m", 1.75)
        self.declare_parameter("redundancy_use_z", False)
        self.declare_parameter("redundancy_log_throttle_s", 1.0)
        self.declare_parameter("poi_sample_period_s", 0.10)   # 10 Hz max
        self.declare_parameter("poi_max_samples", 200)
        self.declare_parameter("poi_min_samples", 5)

        # Pose(map) freshness for redundancy
        self.declare_parameter("pose_map_stale_timeout_s", 0.50)

        # -----------------------------
        # Parameters (DEBUG)
        # -----------------------------
        self.declare_parameter("debug", True)
        self.declare_parameter("debug_hz", 2.0)  # console log frequency
        self.declare_parameter("debug_event_throttle_s", 0.50)

        # bag debug publish rate (numeric)
        self.declare_parameter("debug_pub_hz", 10.0)

        # -----------------------------
        # Topics
        # -----------------------------
        self.declare_parameter("topic_enable_stanley", "/mission_manager/enable_path_follower")
        self.declare_parameter("topic_enable_pbvs", "/mission_manager/enable_pbvs")
        self.declare_parameter("topic_state", "/mission_manager/state")

        self.declare_parameter("topic_yolo_detected", "/yolo_detected")
        self.declare_parameter("topic_yolo_pose_cam", "/yolo_pose_cam")
        self.declare_parameter("topic_investigation_done", "/mission_manager/investigation_done")

        # Redundancy: pose in map
        self.declare_parameter("topic_yolo_pose_map", "/yolo_pose")
        self.declare_parameter("topic_poi_pose", "/mission_manager/poi_pose")

        # Added topics for bag debug
        self.declare_parameter("topic_event", "/mission_manager/event")
        self.declare_parameter("topic_debug", "/mission_manager/debug")

        # -----------------------------
        # Publishers (enables + state)
        # -----------------------------
        self.pub_enable_stanley = self.create_publisher(
            Bool, self.get_parameter("topic_enable_stanley").value, qos
        )
        self.pub_enable_pbvs = self.create_publisher(
            Bool, self.get_parameter("topic_enable_pbvs").value, qos
        )
        self.pub_state = self.create_publisher(
            String, self.get_parameter("topic_state").value, qos
        )

        # REDUNDANCY publisher
        self.pub_poi_pose = self.create_publisher(
            PoseStamped, self.get_parameter("topic_poi_pose").value, qos
        )

        # Added publishers (bag-friendly)
        self.pub_event = self.create_publisher(
            String, self.get_parameter("topic_event").value, qos
        )
        self.pub_debug = self.create_publisher(
            Float32MultiArray, self.get_parameter("topic_debug").value, qos
        )

        # -----------------------------
        # Subscribers (triggers)
        # -----------------------------
        self.sub_detected = self.create_subscription(
            Bool, self.get_parameter("topic_yolo_detected").value, self._cb_detected, qos
        )
        self.sub_pose = self.create_subscription(
            PoseStamped, self.get_parameter("topic_yolo_pose_cam").value, self._cb_pose, qos
        )
        self.sub_done = self.create_subscription(
            Bool, self.get_parameter("topic_investigation_done").value, self._cb_done, qos
        )
        self.sub_pose_map = self.create_subscription(
            PoseStamped, self.get_parameter("topic_yolo_pose_map").value, self._cb_pose_map, qos
        )

        # -----------------------------
        # Internal state
        # -----------------------------
        self.mode: Mode = Mode.MAIN
        self._last_mode_change_t = time.time()

        self._detected_consec = 0
        self._yolo_detected = False

        self._last_pose_t: Optional[float] = None
        self._investigation_done = False  # latched True (see _cb_done)

        self._last_exit_inspection_t = 0.0
        self._inspection_enter_t: Optional[float] = None

        self._switch = SwitchPlan()

        # Redundancy memory
        self._last_pose_map: Optional[PoseStamped] = None
        self._last_pose_map_t: Optional[float] = None
        self._poi_memory: List[Tuple[float, float, float]] = []
        self._t_last_redund_log = 0.0
        self._insp_samples: List[Tuple[float, float, float]] = []
        self._t_last_sample = 0.0

        # Last redundancy decision (for bag plots)
        self._last_redund_dist: float = float("inf")
        self._last_redund_idx: float = -1.0
        self._last_redund_block: bool = False

        # Debug throttling (console)
        self._t_last_debug = 0.0
        self._t_last_event_log = 0.0
        self._prev_logged_detected: Optional[bool] = None
        self._prev_logged_done: Optional[bool] = None

        # Throttled print for pose_map reception (avoid log spam)
        self._t_last_pose_map_dbg = 0.0

        # Debug pub throttling (bag)
        self._t_last_debug_pub = 0.0

        # Start in MAIN:
        self._apply_mode_enables(Mode.MAIN)
        self._publish_state()
        self._publish_event("[BOOT] MissionManager started. Initial mode=MAIN_PATH")

        # Timers
        rate_hz = float(self.get_parameter("rate_hz").value)
        self.timer = self.create_timer(1.0 / max(1e-3, rate_hz), self._tick)

        self._log_startup()

    # -----------------------------
    # Debug helpers
    # -----------------------------
    def _debug_enabled(self) -> bool:
        return bool(self.get_parameter("debug").value)

    def _log_startup(self):
        if not self._debug_enabled():
            return
        self.get_logger().info(
            "MissionManager (DEBUG) started with:\n"
            f"  topics: enable_stanley={self.get_parameter('topic_enable_stanley').value}, "
            f"enable_pbvs={self.get_parameter('topic_enable_pbvs').value}, "
            f"state={self.get_parameter('topic_state').value}\n"
            f"  triggers: yolo_detected={self.get_parameter('topic_yolo_detected').value}, "
            f"yolo_pose_cam={self.get_parameter('topic_yolo_pose_cam').value}, "
            f"investigation_done={self.get_parameter('topic_investigation_done').value}, "
            f"yolo_pose_map={self.get_parameter('topic_yolo_pose_map').value}\n"
            f"  params: enter_detect_required={int(self.get_parameter('enter_detect_required').value)}, "
            f"require_pose_for_enter={bool(self.get_parameter('require_pose_for_enter').value)}, "
            f"pose_stale_timeout_s={float(self.get_parameter('pose_stale_timeout_s').value):.3f}, "
            f"pose_required_max_age_s={float(self.get_parameter('pose_required_max_age_s').value):.2f}, "
            f"switch_delay_s={float(self.get_parameter('switch_delay_s').value):.3f}, "
            f"inspection_min/max={float(self.get_parameter('inspection_min_duration_s').value):.2f}/"
            f"{float(self.get_parameter('inspection_max_duration_s').value):.2f}, "
            f"cooldown={float(self.get_parameter('reenter_cooldown_s').value):.2f}, "
            f"redund_radius={float(self.get_parameter('redundancy_radius_m').value):.2f}, "
            f"pose_map_stale_timeout_s={float(self.get_parameter('pose_map_stale_timeout_s').value):.2f}"
        )

    def _maybe_log_event(self, msg: str, warn: bool = False):
        # console throttled
        if not self._debug_enabled():
            return
        throttle = float(self.get_parameter("debug_event_throttle_s").value)
        now = time.time()
        if (now - self._t_last_event_log) < throttle:
            return
        self._t_last_event_log = now
        if warn:
            self.get_logger().warn(msg)
        else:
            self.get_logger().info(msg)

    def _debug_dump(self):
        if not self._debug_enabled():
            return
        dbg_hz = float(self.get_parameter("debug_hz").value)
        dbg_dt = 1.0 / max(1e-3, dbg_hz)
        now = time.time()
        if (now - self._t_last_debug) < dbg_dt:
            return
        self._t_last_debug = now

        pose_age = None if self._last_pose_t is None else (now - self._last_pose_t)
        pose_map_age = None if self._last_pose_map_t is None else (now - self._last_pose_map_t)

        enter_req = int(self.get_parameter("enter_detect_required").value)
        pose_needed = bool(self.get_parameter("require_pose_for_enter").value)
        pose_ok_enter = self._pose_ok_for_enter() if pose_needed else True
        pose_map_fresh = self._pose_map_is_fresh()

        cooldown = float(self.get_parameter("reenter_cooldown_s").value)
        in_cooldown = (now - self._last_exit_inspection_t) < cooldown

        insp_elapsed = None
        if self._inspection_enter_t is not None:
            insp_elapsed = now - self._inspection_enter_t

        self.get_logger().info(
            "[FSM DBG] "
            f"mode={self.mode.value} | switch_active={self._switch.active} phase={self._switch.phase} "
            f"next={self._switch.next_mode.value if self._switch.active else '-'} | "
            f"detected={self._yolo_detected} consec={self._detected_consec}/{enter_req} | "
            f"pose_needed={pose_needed} pose_ok_enter={pose_ok_enter} pose_age={pose_age if pose_age is not None else 'None'} | "
            f"pose_map_fresh={pose_map_fresh} pose_map_age={pose_map_age if pose_map_age is not None else 'None'} | "
            f"done_latched={self._investigation_done} insp_elapsed={insp_elapsed if insp_elapsed is not None else 'None'} | "
            f"cooldown={in_cooldown} | poi_mem={len(self._poi_memory)} insp_samples={len(self._insp_samples)} | "
            f"last_redund: block={self._last_redund_block} idx={self._last_redund_idx} dist={self._last_redund_dist:.2f}"
        )

    # -----------------------------
    # Bag debug publishing
    # -----------------------------
    def _publish_event(self, text: str):
        m = String()
        m.data = str(text)
        self.pub_event.publish(m)

    def _maybe_publish_debug_topics(self):
        dbg_hz = float(self.get_parameter("debug_pub_hz").value)
        if dbg_hz <= 0.0:
            return
        now = time.time()
        dt = 1.0 / max(1e-3, dbg_hz)
        if (now - self._t_last_debug_pub) < dt:
            return
        self._t_last_debug_pub = now

        # ages
        pose_age = float("nan") if self._last_pose_t is None else (now - self._last_pose_t)
        pose_ok_enter = 1.0 if (self._pose_ok_for_enter() if bool(self.get_parameter("require_pose_for_enter").value) else True) else 0.0
        pose_map_age = float("nan") if self._last_pose_map_t is None else (now - self._last_pose_map_t)
        pose_map_fresh = 1.0 if self._pose_map_is_fresh() else 0.0

        # inspection elapsed
        insp_elapsed = 0.0
        if self._inspection_enter_t is not None:
            insp_elapsed = max(0.0, now - self._inspection_enter_t)

        # cooldown remaining
        cooldown = float(self.get_parameter("reenter_cooldown_s").value)
        cd_rem = max(0.0, cooldown - (now - self._last_exit_inspection_t))

        mode_id = 0.0 if self.mode == Mode.MAIN else 1.0

        arr = Float32MultiArray()
        arr.data = [
            float(now),
            float(mode_id),
            1.0 if self._switch.active else 0.0,
            float(self._switch.phase),
            1.0 if self._yolo_detected else 0.0,
            float(self._detected_consec),
            float(pose_age),
            float(pose_ok_enter),
            float(pose_map_age),
            float(pose_map_fresh),
            1.0 if self._investigation_done else 0.0,
            float(insp_elapsed),
            float(cd_rem),
            float(len(self._poi_memory)),
            float(len(self._insp_samples)),
            float(self._last_redund_dist if math.isfinite(self._last_redund_dist) else float("inf")),
            float(self._last_redund_idx),
            1.0 if self._last_redund_block else 0.0,
        ]
        self.pub_debug.publish(arr)

    # -----------------------------
    # Callbacks
    # -----------------------------
    def _cb_detected(self, msg: Bool):
        v = bool(msg.data)
        self._yolo_detected = v
        if v:
            self._detected_consec += 1
        else:
            self._detected_consec = 0

        if self._prev_logged_detected is None or v != self._prev_logged_detected:
            self._prev_logged_detected = v
            self._maybe_log_event(f"[EVENT] yolo_detected changed -> {v}")
            self._publish_event(f"[EVENT] yolo_detected changed -> {v}")

    def _cb_pose(self, msg: PoseStamped):
        self._last_pose_t = time.time()

    def _cb_pose_map(self, msg: PoseStamped):
        self._last_pose_map = msg
        self._last_pose_map_t = time.time()

        if self._debug_enabled():
            now = time.time()
            if (now - self._t_last_pose_map_dbg) > 1.0:
                self._t_last_pose_map_dbg = now
                self.get_logger().info(
                    f"[DBG] got /yolo_pose(map): x={msg.pose.position.x:.2f} y={msg.pose.position.y:.2f}"
                )

    def _cb_done(self, msg: Bool):
        v = bool(msg.data)
        if v:
            self._investigation_done = True

        if self._prev_logged_done is None or v != self._prev_logged_done:
            self._prev_logged_done = v
            self._maybe_log_event(f"[EVENT] investigation_done changed -> {v}")
            self._publish_event(f"[EVENT] investigation_done changed -> {v}")

    # -----------------------------
    # Helpers
    # -----------------------------
    def _pose_is_fresh(self) -> bool:
        stale = float(self.get_parameter("pose_stale_timeout_s").value)
        if self._last_pose_t is None:
            return False
        return (time.time() - self._last_pose_t) <= stale

    def _pose_ok_for_enter(self) -> bool:
        """Looser pose requirement used only for entering INSPECTION."""
        if self._last_pose_t is None:
            return False
        max_age = float(self.get_parameter("pose_required_max_age_s").value)
        return (time.time() - self._last_pose_t) <= max_age

    def _pose_map_is_fresh(self) -> bool:
        stale = float(self.get_parameter("pose_map_stale_timeout_s").value)
        if self._last_pose_map_t is None:
            return False
        return (time.time() - self._last_pose_map_t) <= stale

    def _get_candidate_xyz(self) -> Optional[Tuple[float, float, float]]:
        if self._last_pose_map is None or (not self._pose_map_is_fresh()):
            return None
        p = self._last_pose_map.pose.position
        return (float(p.x), float(p.y), float(p.z))

    def _nearest_poi(self, xyz: Tuple[float, float, float]) -> Tuple[Optional[int], float]:
        if not self._poi_memory:
            return None, float("inf")

        use_z = bool(self.get_parameter("redundancy_use_z").value)
        best_i = None
        best_d = float("inf")
        x, y, z = xyz

        for i, (px, py, pz) in enumerate(self._poi_memory):
            dx = x - px
            dy = y - py
            dz = (z - pz) if use_z else 0.0
            d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if d < best_d:
                best_d = d
                best_i = i

        return best_i, best_d

    def _log_redund_block(self, msg: str):
        dt = float(self.get_parameter("redundancy_log_throttle_s").value)
        now = time.time()
        if (now - self._t_last_redund_log) >= dt:
            self._t_last_redund_log = now
            self._maybe_log_event(msg, warn=True)
            self._publish_event(msg)

    def _publish_state(self):
        s = String()
        s.data = str(self.mode.value)
        self.pub_state.publish(s)

    def _set_enable(self, pub, value: bool):
        m = Bool()
        m.data = bool(value)
        pub.publish(m)

    def _apply_mode_enables(self, mode: Mode):
        if mode == Mode.MAIN:
            self._set_enable(self.pub_enable_pbvs, False)
            self._set_enable(self.pub_enable_stanley, True)
        elif mode == Mode.INSPECTION:
            self._set_enable(self.pub_enable_stanley, False)
            self._set_enable(self.pub_enable_pbvs, True)
        else:
            self._set_enable(self.pub_enable_pbvs, False)
            self._set_enable(self.pub_enable_stanley, False)

    def _start_switch(self, next_mode: Mode, reason: str):
        if self._switch.active:
            return

        self._switch.active = True
        self._switch.start_t = time.time()
        self._switch.next_mode = next_mode
        self._switch.phase = 1

        # disable both (phase A)
        self._set_enable(self.pub_enable_pbvs, False)
        self._set_enable(self.pub_enable_stanley, False)

        msg = f"[FSM] START_SWITCH {self.mode.value} -> {next_mode.value} | reason={reason}"
        self._maybe_log_event(msg)
        self._publish_event(msg)

    def _complete_switch_if_ready(self):
        if not self._switch.active:
            return

        delay_s = float(self.get_parameter("switch_delay_s").value)
        if (time.time() - self._switch.start_t) < delay_s:
            return

        prev_mode = self.mode
        self.mode = self._switch.next_mode
        self._last_mode_change_t = time.time()

        # finalize state transition
        if self.mode == Mode.INSPECTION:
            self._inspection_enter_t = self._last_mode_change_t
            self._investigation_done = False
            self._last_redund_block = False
            self._last_redund_idx = -1.0
            self._last_redund_dist = float("inf")
            self._publish_event("[FSM] ENTER INSPECTION (PBVS ON, Stanley OFF)")
        else:
            # leaving inspection
            if self._inspection_enter_t is not None:
                self._last_exit_inspection_t = time.time()

            # consolidate POI only if we are exiting because "done" became true at some point
            if (prev_mode == Mode.INSPECTION) and self._investigation_done:
                nmin = int(self.get_parameter("poi_min_samples").value)
                if len(self._insp_samples) < nmin:
                    self._publish_event(f"[POI] NOT stored: too few samples ({len(self._insp_samples)}/{nmin})")
                else:
                    xyz = self._consolidate_samples_mean()
                    if xyz is not None:
                        idx, dist = self._nearest_poi(xyz)
                        radius = float(self.get_parameter("redundancy_radius_m").value)
                        if idx is not None and dist < radius:
                            self._poi_memory[idx] = xyz
                            self._publish_event(f"[POI] updated idx={idx} dist={dist:.2f} xyz={xyz}")
                        else:
                            self._poi_memory.append(xyz)
                            self._publish_event(
                                f"[POI] added idx={len(self._poi_memory)-1} xyz={xyz} | total={len(self._poi_memory)}"
                            )
                        self._publish_poi_pose(xyz)
                    else:
                        self._publish_event("[POI] NOT stored: consolidate failed")

            self._insp_samples.clear()
            self._t_last_sample = 0.0
            self._inspection_enter_t = None
            self._investigation_done = False
            self._publish_event("[FSM] ENTER MAIN_PATH (Stanley ON, PBVS OFF)")

        self._switch.active = False
        self._switch.phase = 0

        self._apply_mode_enables(self.mode)
        self._publish_state()

    # -----------------------------
    # POI sampling / consolidate / publish
    # -----------------------------
    def _maybe_sample_poi(self):
        if self.mode != Mode.INSPECTION:
            return

        xyz = self._get_candidate_xyz()
        if xyz is None:
            return

        period = float(self.get_parameter("poi_sample_period_s").value)
        now = time.time()
        if (now - self._t_last_sample) < period:
            return
        self._t_last_sample = now

        max_n = int(self.get_parameter("poi_max_samples").value)
        if len(self._insp_samples) < max_n:
            self._insp_samples.append(xyz)

    def _consolidate_samples_mean(self) -> Optional[Tuple[float, float, float]]:
        n = len(self._insp_samples)
        if n <= 0:
            return None
        sx = sy = sz = 0.0
        for x, y, z in self._insp_samples:
            sx += x
            sy += y
            sz += z
        return (sx / n, sy / n, sz / n)

    def _publish_poi_pose(self, xyz: Tuple[float, float, float]):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(xyz[0])
        msg.pose.position.y = float(xyz[1])
        msg.pose.position.z = float(xyz[2])
        msg.pose.orientation.w = 1.0
        self.pub_poi_pose.publish(msg)

    # -----------------------------
    # Main loop
    # -----------------------------
    def _tick(self):
        # console debug + bag debug
        self._debug_dump()
        self._maybe_publish_debug_topics()

        # publish state at tick rate (useful for bag alignment)
        self._publish_state()

        if self._switch.active:
            self._complete_switch_if_ready()
            return

        # keep enables coherent even if something external restarts a node
        self._apply_mode_enables(self.mode)

        # -----------------------------
        # Entry condition for INSPECTION
        # -----------------------------
        if self.mode == Mode.MAIN:
            cooldown = float(self.get_parameter("reenter_cooldown_s").value)
            if (time.time() - self._last_exit_inspection_t) < cooldown:
                return

            required = int(self.get_parameter("enter_detect_required").value)
            require_pose = bool(self.get_parameter("require_pose_for_enter").value)

            detected_ok = self._detected_consec >= required

            # IMPORTANT: use looser entry pose check (pose_required_max_age_s)
            pose_ok_enter = self._pose_ok_for_enter() if require_pose else True

            if detected_ok and pose_ok_enter:
                # default: not blocked
                self._last_redund_block = False
                self._last_redund_idx = -1.0
                self._last_redund_dist = float("inf")

                # redundancy gate (only if enabled and we already have memory)
                if bool(self.get_parameter("redundancy_enable").value) and self._poi_memory:
                    xyz = self._get_candidate_xyz()

                    if xyz is None:
                        strict = bool(self.get_parameter("redundancy_strict_entry").value)
                        if strict:
                            self._last_redund_block = True
                            self._log_redund_block(
                                "[FSM] entry blocked: POI memory active but no fresh /yolo_pose(map) -> cannot check redundancy"
                            )
                            self._detected_consec = 0  # avoid hammering
                            return
                        else:
                            self._publish_event(
                                "[FSM] entry allowed: skipping redundancy check (no fresh /yolo_pose(map))"
                            )
                            # proceed without redundancy check

                    # only compute nearest if we actually have xyz
                    if xyz is not None:
                        idx, dist = self._nearest_poi(xyz)
                        self._last_redund_idx = float(idx) if idx is not None else -1.0
                        self._last_redund_dist = float(dist)

                        radius = float(self.get_parameter("redundancy_radius_m").value)
                        if (idx is not None) and (dist < radius):
                            self._last_redund_block = True
                            self._log_redund_block(
                                f"[FSM] entry blocked: redundant target (dist={dist:.2f}m < {radius:.2f}m) idx={idx}"
                            )
                            self._detected_consec = 0
                            return
                        else:
                            self._publish_event(
                                f"[FSM] redundancy check: OK (nearest_dist={dist:.2f}m, radius={radius:.2f}m)"
                            )

                # enter inspection
                self._start_switch(Mode.INSPECTION, reason="entry_condition_met (detected_consec+pose_ok_enter)")
                return

            # optional: log why blocked (pose too old)
            if detected_ok and require_pose and (not pose_ok_enter):
                self._maybe_log_event(
                    "[FSM] entry blocked: detected_ok but pose NOT recent enough (require_pose_for_enter=True)",
                    warn=True,
                )

        # -----------------------------
        # Exit condition for INSPECTION
        # -----------------------------
        if self.mode == Mode.INSPECTION:
            self._maybe_sample_poi()

            t_now = time.time()
            min_d = float(self.get_parameter("inspection_min_duration_s").value)
            max_d = float(self.get_parameter("inspection_max_duration_s").value)

            enter_t = self._inspection_enter_t if self._inspection_enter_t is not None else t_now
            elapsed = t_now - enter_t

            if elapsed >= max_d:
                self._start_switch(Mode.MAIN, reason=f"inspection_max_duration_reached ({elapsed:.2f}s)")
                return

            if self._investigation_done and elapsed >= min_d:
                self._start_switch(
                    Mode.MAIN,
                    reason=f"investigation_done (elapsed={elapsed:.2f}s >= min={min_d:.2f})"
                )
                return


def main():
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
