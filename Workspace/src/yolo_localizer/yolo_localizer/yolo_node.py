##################################################################################### VERSIONE CSV #######################################################à

#!/usr/bin/env python3
# import os
# import time
# import math
# import csv
# import traceback
# from typing import Optional, Tuple

# import numpy as np
# import cv2
# import torch

# import rclpy
# from rclpy.node import Node

# from sensor_msgs.msg import Image
# from geometry_msgs.msg import PointStamped
# from std_msgs.msg import Bool, Float32

# from cv_bridge import CvBridge
# from ultralytics import YOLO

# from message_filters import Subscriber, ApproximateTimeSynchronizer


# # ------------------------------------------------------------
# # Utility
# # ------------------------------------------------------------
# def stamp_to_ros_time_s(stamp_msg) -> float:
#     return float(stamp_msg.sec) + 1e-9 * float(stamp_msg.nanosec)


# def nan() -> float:
#     return float("nan")


# # ------------------------------------------------------------
# # Node
# # ------------------------------------------------------------
# class YoloIBVS(Node):
#     """
#     YOLO su stereo (left/right) + CSV logger (per B(s)).

#     CSV columns (come screenshot):
#       ros_time_s, frame_id,
#       conf_left, area_left_px2, s_left_sqrt_area,
#       conf_right, area_right_px2, s_right_sqrt_area,
#       uL, vL, uR, vR

#     NOTE:
#       - Nessuna triangolazione / pose 3D.
#       - Logga 1 riga per coppia di frame sincronizzati in cui c'è almeno 1 detection
#         (configurabile con log_requires_both_sides).
#     """

#     def __init__(self):
#         super().__init__("yolo_ibvs")

#         self.bridge = CvBridge()

#         # -----------------------------
#         # Parameters
#         # -----------------------------
#         self.declare_parameter(
#             "model_path",
#             "/home/matths/Desktop/RETIYOLO/piantaleft_v4_pretrained_aug_in_dataset_aug_in_train/weights/best.pt",
#         )
#         self.declare_parameter("device", "cuda")  # "cuda" / "cpu"
#         self.declare_parameter("conf_threshold", 0.10)

#         # Sync
#         self.declare_parameter("sync_queue", 30)
#         self.declare_parameter("sync_slop", 0.03)

#         # CSV
#         self.declare_parameter("save_csv", True)
#         self.declare_parameter("csv_path", "/home/matths/Desktop/dati_esperimenti/pianta/dati_aug_aug/area_conf_log_aug_aug.csv")
#         self.declare_parameter("log_requires_both_sides", False)  # True => logga solo se L e R hanno detection

#         # Publish policy
#         self.declare_parameter("publish_detected_every_frame", True)

#         # -----------------------------
#         # YOLO
#         # -----------------------------
#         model_path = str(self.get_parameter("model_path").value)
#         device_req = str(self.get_parameter("device").value)
#         self.conf_threshold = float(self.get_parameter("conf_threshold").value)

#         self.model = YOLO(model_path)

#         # scelta device robusta
#         if device_req == "cuda" and not torch.cuda.is_available():
#             self.get_logger().warn("CUDA richiesta ma non disponibile. Uso CPU.")
#             device_req = "cpu"
#         try:
#             self.model.to(device_req)
#         except Exception as e:
#             self.get_logger().warn(f"Impossibile spostare YOLO su device='{device_req}': {e}")

#         self.get_logger().info(f"YOLO model path: {model_path}")
#         self.get_logger().info(f"YOLO device: {device_req}")
#         self.get_logger().info(f"YOLO conf_threshold: {self.conf_threshold:.3f}")

#         # -----------------------------
#         # Publishers (debug/IBVS)
#         # -----------------------------
#         self.pub_img_L = self.create_publisher(Image, "/ibvs/image_annot_left", 10)
#         self.pub_feat_L = self.create_publisher(PointStamped, "/ibvs/feature_left", 10)

#         self.pub_img_R = self.create_publisher(Image, "/ibvs/image_annot_right", 10)
#         self.pub_feat_R = self.create_publisher(PointStamped, "/ibvs/feature_right", 10)

#         # -----------------------------
#         # Publishers (pipeline utili per B(s))
#         # -----------------------------
#         self.pub_detected = self.create_publisher(Bool, "/yolo_detected", 10)
#         self.pub_yolo_feature = self.create_publisher(PointStamped, "/yolo_feature", 10)
#         self.pub_conf_left = self.create_publisher(Float32, "/yolo_confidence_left", 10)
#         self.pub_conf_right = self.create_publisher(Float32, "/yolo_confidence_right", 10)
#         self.pub_conf_area = self.create_publisher(PointStamped, "/yolo_conf_area", 10)  # x=area, y=conf_left, z=sqrt(area)

#         # -----------------------------
#         # CSV init
#         # -----------------------------
#         self._csv_file = None
#         self._csv_writer = None
#         self._csv_init()

#         # -----------------------------
#         # Stereo subscribers (sync)
#         # -----------------------------
#         self.left_img_sub = Subscriber(self, Image, "/omnicar/camera_left_image")
#         self.right_img_sub = Subscriber(self, Image, "/omnicar/camera_right_image")

#         sync = ApproximateTimeSynchronizer(
#             [self.left_img_sub, self.right_img_sub],
#             queue_size=int(self.get_parameter("sync_queue").value),
#             slop=float(self.get_parameter("sync_slop").value),
#         )
#         sync.registerCallback(self.synced_callback)

#         self._detected_state = False
#         self.get_logger().info("YoloIBVS (stereo+CSV) avviato.")

#     # ============================================================
#     # CSV
#     # ============================================================
#     def _csv_init(self):
#         if not bool(self.get_parameter("save_csv").value):
#             return
#         csv_path = str(self.get_parameter("csv_path").value)
#         os.makedirs(os.path.dirname(csv_path), exist_ok=True)
#         new_file = not os.path.exists(csv_path)

#         self._csv_file = open(csv_path, "a", newline="")
#         self._csv_writer = csv.writer(self._csv_file)

#         if new_file:
#             self._csv_writer.writerow([
#                 "ros_time_s", "frame_id",
#                 "conf_left", "area_left_px2", "s_left_sqrt_area",
#                 "conf_right", "area_right_px2", "s_right_sqrt_area",
#                 "uL", "vL", "uR", "vR",
#             ])
#             self._csv_file.flush()

#     def _csv_log(
#         self,
#         ros_time_s: float,
#         frame_id: str,
#         conf_left: float,
#         area_left_px2: float,
#         s_left: float,
#         conf_right: float,
#         area_right_px2: float,
#         s_right: float,
#         uL: float,
#         vL: float,
#         uR: float,
#         vR: float,
#     ):
#         if self._csv_writer is None:
#             return

#         self._csv_writer.writerow([
#             f"{ros_time_s:.9f}", frame_id,
#             f"{conf_left:.6f}" if np.isfinite(conf_left) else "nan",
#             f"{area_left_px2:.2f}" if np.isfinite(area_left_px2) else "nan",
#             f"{s_left:.6f}" if np.isfinite(s_left) else "nan",
#             f"{conf_right:.6f}" if np.isfinite(conf_right) else "nan",
#             f"{area_right_px2:.2f}" if np.isfinite(area_right_px2) else "nan",
#             f"{s_right:.6f}" if np.isfinite(s_right) else "nan",
#             f"{uL:.3f}" if np.isfinite(uL) else "nan",
#             f"{vL:.3f}" if np.isfinite(vL) else "nan",
#             f"{uR:.3f}" if np.isfinite(uR) else "nan",
#             f"{vR:.3f}" if np.isfinite(vR) else "nan",
#         ])
#         self._csv_file.flush()

#     # ============================================================
#     # YOLO helpers
#     # ============================================================
#     def _yolo_best_box(self, bgr_img: np.ndarray) -> Optional[Tuple[float, float, float, float, float]]:
#         """
#         Return best box as (x1,y1,x2,y2,conf) or None.
#         """
#         res = self.model.predict(bgr_img, verbose=False, conf=self.conf_threshold)
#         if (not res) or (res[0].boxes is None) or (len(res[0].boxes) == 0):
#             return None

#         xyxy = res[0].boxes.xyxy.cpu().numpy()
#         confs = res[0].boxes.conf.cpu().numpy()
#         i_best = int(np.argmax(confs))

#         x1, y1, x2, y2 = xyxy[i_best]
#         c = float(confs[i_best])
#         return (float(x1), float(y1), float(x2), float(y2), c)

#     @staticmethod
#     def _box_center(box) -> Tuple[float, float, float]:
#         x1, y1, x2, y2, c = box
#         return 0.5 * (x1 + x2), 0.5 * (y1 + y2), float(c)

#     @staticmethod
#     def _box_area_px2(box) -> float:
#         x1, y1, x2, y2, _ = box
#         return float(max(0.0, (x2 - x1)) * max(0.0, (y2 - y1)))

#     @staticmethod
#     def _annotate_img(img: np.ndarray, box) -> np.ndarray:
#         x1, y1, x2, y2, c = box
#         u = 0.5 * (x1 + x2)
#         v = 0.5 * (y1 + y2)
#         out = img.copy()
#         cv2.rectangle(out, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
#         cv2.circle(out, (int(u), int(v)), 5, (0, 0, 255), -1)
#         cv2.putText(out, f"{c:.2f}", (int(x1), max(20, int(y1) - 10)),
#                     cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
#         return out

#     # ============================================================
#     # Main synced callback
#     # ============================================================
#     def synced_callback(self, left_msg: Image, right_msg: Image):
#         try:
#             # decode
#             imgL = self.bridge.imgmsg_to_cv2(left_msg, "bgr8")
#             imgR = self.bridge.imgmsg_to_cv2(right_msg, "bgr8")
#             if imgL is None or imgL.size == 0 or imgR is None or imgR.size == 0:
#                 self.get_logger().warn("[SYNC] Frame vuoto ricevuto.")
#                 return

#             # YOLO
#             t0 = time.time()
#             boxL = self._yolo_best_box(imgL)
#             boxR = self._yolo_best_box(imgR)
#             inf_dt = time.time() - t0

#             detL = boxL is not None
#             detR = boxR is not None
#             any_det = detL or detR

#             # /yolo_detected
#             publish_every = bool(self.get_parameter("publish_detected_every_frame").value)
#             if publish_every:
#                 self.pub_detected.publish(Bool(data=bool(any_det)))
#                 self._detected_state = bool(any_det)
#             else:
#                 if bool(any_det) != self._detected_state:
#                     self.pub_detected.publish(Bool(data=bool(any_det)))
#                     self._detected_state = bool(any_det)

#             if not any_det:
#                 self.get_logger().info(f"[YOLO-SYNC] no boxes | inf={inf_dt:.3f}s")
#                 return

#             # Defaults (NaN)
#             uL = vL = cL = aL = sL = nan()
#             uR = vR = cR = aR = sR = nan()

#             # LEFT publish + measures
#             if detL:
#                 uL, vL, cL = self._box_center(boxL)
#                 aL = self._box_area_px2(boxL)
#                 sL = float(math.sqrt(aL)) if aL > 0.0 else nan()

#                 imgA = self._annotate_img(imgL, boxL)
#                 msgA = self.bridge.cv2_to_imgmsg(imgA, "bgr8")
#                 msgA.header = left_msg.header
#                 self.pub_img_L.publish(msgA)

#                 p = PointStamped()
#                 p.header = left_msg.header
#                 p.point.x = float(uL)
#                 p.point.y = float(vL)
#                 p.point.z = float(cL)
#                 self.pub_feat_L.publish(p)

#                 self.pub_conf_left.publish(Float32(data=float(cL)))

#                 # /yolo_feature (convenzione: left)
#                 feat = PointStamped()
#                 feat.header = left_msg.header
#                 feat.point.x = float(uL)
#                 feat.point.y = float(vL)
#                 feat.point.z = 0.0
#                 self.pub_yolo_feature.publish(feat)

#                 # /yolo_conf_area (planner B(s))
#                 pa = PointStamped()
#                 pa.header = left_msg.header
#                 pa.point.x = float(aL)   # area px^2
#                 pa.point.y = float(cL)   # conf left
#                 pa.point.z = float(sL)   # sqrt(area)
#                 self.pub_conf_area.publish(pa)

#             # RIGHT publish + measures
#             if detR:
#                 uR, vR, cR = self._box_center(boxR)
#                 aR = self._box_area_px2(boxR)
#                 sR = float(math.sqrt(aR)) if aR > 0.0 else nan()

#                 imgA = self._annotate_img(imgR, boxR)
#                 msgA = self.bridge.cv2_to_imgmsg(imgA, "bgr8")
#                 msgA.header = right_msg.header
#                 self.pub_img_R.publish(msgA)

#                 p = PointStamped()
#                 p.header = right_msg.header
#                 p.point.x = float(uR)
#                 p.point.y = float(vR)
#                 p.point.z = float(cR)
#                 self.pub_feat_R.publish(p)

#                 self.pub_conf_right.publish(Float32(data=float(cR)))

#             # CSV policy
#             if bool(self.get_parameter("log_requires_both_sides").value) and not (detL and detR):
#                 return

#             ros_time_s = stamp_to_ros_time_s(left_msg.header.stamp)
#             frame_id = left_msg.header.frame_id if left_msg.header.frame_id else "unknown"

#             self._csv_log(
#                 ros_time_s=ros_time_s,
#                 frame_id=frame_id,
#                 conf_left=float(cL),
#                 area_left_px2=float(aL),
#                 s_left=float(sL),
#                 conf_right=float(cR),
#                 area_right_px2=float(aR),
#                 s_right=float(sR),
#                 uL=float(uL),
#                 vL=float(vL),
#                 uR=float(uR),
#                 vR=float(vR),
#             )

#             self.get_logger().info(
#                 f"[YOLO-SYNC] L={detL} R={detR} | "
#                 f"confL={cL if np.isfinite(cL) else 'nan'} confR={cR if np.isfinite(cR) else 'nan'} | "
#                 f"inf={inf_dt:.3f}s"
#             )

#         except Exception as e:
#             self.get_logger().error(f"[SYNC] Errore: {e}\n{traceback.format_exc()}")

#     def destroy_node(self):
#         try:
#             if self._csv_file is not None:
#                 self._csv_file.flush()
#                 self._csv_file.close()
#         except Exception:
#             pass
#         super().destroy_node()


# def main():
#     rclpy.init()
#     node = YoloIBVS()
#     try:
#         rclpy.spin(node)
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()


# if __name__ == "__main__":
#     main()
############################################# MISSION MANAGER READY ###############################################
#!/usr/bin/env python3
import os
import time
import math
import csv
from collections import defaultdict, deque
from typing import Optional, List, Tuple

import numpy as np
import cv2

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, PointStamped
from std_msgs.msg import Bool, Float32

from cv_bridge import CvBridge
from ultralytics import YOLO

from message_filters import Subscriber, ApproximateTimeSynchronizer

import tf2_ros
import tf2_geometry_msgs


# ------------------------------------------------------------
# Utility
# ------------------------------------------------------------
def clamp(v: float, lo: float, hi: float) -> float:
    return float(max(lo, min(hi, v)))


def stamp_to_ros_time_s(stamp_msg) -> float:
    return float(stamp_msg.sec) + 1e-9 * float(stamp_msg.nanosec)


# ------------------------------------------------------------
# Node
# ------------------------------------------------------------
class YoloIBVSStereo(Node):
    """
    Unione di:
      - YOLO per-side (debug immagini + feature) stile YoloIBVS
      - Stereo pairing + refine + triangolazione + publish pose_cam/pose_map stile nodo stereo precedente

    Topic "pipeline" (FSM/planner/controller):
      - /yolo_detected (Bool)
      - /yolo_feature (PointStamped, u,v nel frame left)
      - /yolo_pose_cam (PoseStamped, frame left cam)
      - /yolo_pose (PoseStamped, map)
      - /yolo_confidence_left, /yolo_confidence_right
      - /yolo_conf_area (PointStamped: x=area_px2, y=conf_left, z=sqrt(area))

    Topic debug/IBVS:
      - /ibvs/image_annot_left, /ibvs/image_annot_right
      - /ibvs/feature_left, /ibvs/feature_right   (x=u, y=v, z=conf)
    """

    def __init__(self):
        super().__init__("yolo_ibvs_stereo")

        self.bridge = CvBridge()

        # -----------------------------
        # Parameters
        # -----------------------------
        # self.declare_parameter("model_path", "/home/matths/runs/detect/train/weights/best.pt")
        # self.declare_parameter("model_path", "/home/matths/Desktop/RETIYOLO/piantaleft_v2_pretrained_noaug/weights/best.pt")
        # self.declare_parameter("model_path", "/home/matths/Desktop/RETIYOLO/piantaleft_v3_pretrained_aug_in_dataset/weights/best.pt")
        self.declare_parameter("model_path", "/home/matths/Desktop/RETIYOLO/piantaleft_v4_pretrained_aug_in_dataset_aug_in_train/weights/best.pt")
        self.declare_parameter("device", "cuda")  # "cuda" / "cpu"
        self.declare_parameter("conf_threshold", 0.1)

        # Sync
        self.declare_parameter("sync_queue", 30)
        self.declare_parameter("sync_slop", 0.03)

        # Pairing
        self.declare_parameter("pair_cost_thr", 1e6)

        # Epipolar fallback
        self.declare_parameter("enable_epipolar_fallback", True)
        self.declare_parameter("epi_band_half_height_px", 30)
        self.declare_parameter("epi_match_thresh", 0.40)
        self.declare_parameter("min_disparity_px", 2.0)
        self.declare_parameter("max_disparity_px", 400.0)

        # Triangulation checks
        self.declare_parameter("min_range_m", 0.0)       # 0.0 => non blocca vicino
        self.declare_parameter("max_depth_z_m", 10.0)
        self.declare_parameter("log_near_rejects", False)

        # Detected publishing policy
        self.declare_parameter("publish_detected_every_frame", True)

        # Stability filter
        self.declare_parameter("acceptance_threshold_m", 0.05)
        self.declare_parameter("timeout_seconds", 3.0)

        # Debug logs
        self.declare_parameter("debug_yolo", True)
        self.declare_parameter("debug_skip", True)
        self.declare_parameter("debug_match", True)
        self.declare_parameter("debug_publish_cam", True)
        self.declare_parameter("debug_frame_summary", True)
        self.declare_parameter("debug_max_confs_print", 8)

        # Debug images saving (optional)
        self.declare_parameter("save_debug_images", False)
        self.declare_parameter("save_dir", "/home/matths/Desktop/yolo_debug")
        self.declare_parameter("save_every_n", 10)

        # CSV logging (optional)
        self.declare_parameter("save_csv", False)
        self.declare_parameter("csv_path", "/home/matths/Desktop/dati_esperimenti/area_conf_log_plant_aug_morepiante.csv")

        # -----------------------------
        # IO: Publishers (pipeline)
        # -----------------------------
        self.pose_pub_map = self.create_publisher(PoseStamped, "/yolo_pose", 10)
        self.pose_pub_cam = self.create_publisher(PoseStamped, "/yolo_pose_cam", 10)
        self.yolo_event_pub = self.create_publisher(Bool, "/yolo_detected", 10)

        self.pub_conf_left = self.create_publisher(Float32, "/yolo_confidence_left", 10)
        self.pub_conf_right = self.create_publisher(Float32, "/yolo_confidence_right", 10)
        self.pub_conf_area = self.create_publisher(PointStamped, "/yolo_conf_area", 10)
        self.pub_yolo_feature = self.create_publisher(PointStamped, "/yolo_feature", 10)

        # -----------------------------
        # IO: Publishers (debug/IBVS)
        # -----------------------------
        self.pub_img_L = self.create_publisher(Image, "/ibvs/image_annot_left", 10)
        self.pub_img_R = self.create_publisher(Image, "/ibvs/image_annot_right", 10)
        self.pub_feat_L = self.create_publisher(PointStamped, "/ibvs/feature_left", 10)
        self.pub_feat_R = self.create_publisher(PointStamped, "/ibvs/feature_right", 10)

        # -----------------------------
        # TF
        # -----------------------------
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # -----------------------------
        # Intrinsics + baseline
        # -----------------------------
        self.fx = self.fy = self.cx = self.cy = None
        self.baseline = None
        self.left_info_received = False
        self.right_info_received = False

        self.left_info_sub = self.create_subscription(
            CameraInfo, "/omnicar/camera_left_info", self.left_info_callback, 10
        )
        self.right_info_sub = self.create_subscription(
            CameraInfo, "/omnicar/camera_right_info", self.right_info_callback, 10
        )

        # -----------------------------
        # YOLO
        # -----------------------------
        model_path = str(self.get_parameter("model_path").value)
        device = str(self.get_parameter("device").value)
        self.conf_threshold = float(self.get_parameter("conf_threshold").value)

        self.model = YOLO(model_path)
        try:
            self.model.to(device)
        except Exception as e:
            self.get_logger().warn(f"Impossibile spostare YOLO su device='{device}': {e}")

        self.get_logger().info(f"YOLO model path: {model_path}")
        self.get_logger().info(f"YOLO names: {self.model.names}")
        self.get_logger().info(f"YOLO conf_threshold: {self.conf_threshold:.3f}")

        # -----------------------------
        # Stability filter + state
        # -----------------------------
        self.pose_history = defaultdict(lambda: deque(maxlen=2))
        self.acceptance_threshold = float(self.get_parameter("acceptance_threshold_m").value)
        self.last_seen = {}
        self.timeout_seconds = float(self.get_parameter("timeout_seconds").value)

        self._detected_state = False
        self._frame_count = 0
        self._last_yolo_event_wall = 0.0

        # -----------------------------
        # CSV init
        # -----------------------------
        self._csv_file = None
        self._csv_writer = None
        self._csv_init()

        # -----------------------------
        # Debug folder
        # -----------------------------
        self.save_debug_images = bool(self.get_parameter("save_debug_images").value)
        self.save_dir = str(self.get_parameter("save_dir").value)
        self.save_every_n = int(self.get_parameter("save_every_n").value)
        if self.save_debug_images:
            os.makedirs(self.save_dir, exist_ok=True)

        # -----------------------------
        # Stereo subscribers (sync)
        # -----------------------------
        self.left_img_sub = Subscriber(self, Image, "/omnicar/camera_left_image")
        self.right_img_sub = Subscriber(self, Image, "/omnicar/camera_right_image")

        self._sync_started = False
        self.get_logger().info("Nodo avviato. In attesa di CameraInfo per inizializzare sync + baseline...")

    # ============================================================
    # CSV
    # ============================================================
    def _csv_init(self):
        if not bool(self.get_parameter("save_csv").value):
            return
        csv_path = str(self.get_parameter("csv_path").value)
        os.makedirs(os.path.dirname(csv_path), exist_ok=True)
        new_file = not os.path.exists(csv_path)
        self._csv_file = open(csv_path, "a", newline="")
        self._csv_writer = csv.writer(self._csv_file)
        if new_file:
            self._csv_writer.writerow([
                "ros_time_s", "frame_id",
                "conf_left", "area_left_px2", "s_left_sqrt_area",
                "conf_right", "area_right_px2", "s_right_sqrt_area",
                "uL", "vL", "uR", "vR",
                "X_cam_x", "X_cam_y", "X_cam_z", "d_cam_norm"
            ])
            self._csv_file.flush()

    def _csv_log(self,
                 ros_time_s: float, frame_id: str,
                 conf_left: float, area_left: float, s_left: float,
                 conf_right: float, area_right: float, s_right: float,
                 uL: float, vL: float, uR: float, vR: float,
                 X_cam: Optional[np.ndarray]):
        if self._csv_writer is None:
            return
        d_norm = float(np.linalg.norm(X_cam)) if X_cam is not None else float("nan")
        self._csv_writer.writerow([
            f"{ros_time_s:.9f}", frame_id,
            f"{conf_left:.6f}", f"{area_left:.2f}", f"{s_left:.6f}",
            f"{conf_right:.6f}", f"{area_right:.2f}", f"{s_right:.6f}",
            f"{uL:.3f}", f"{vL:.3f}", f"{uR:.3f}", f"{vR:.3f}",
            f"{float(X_cam[0]):.6f}" if X_cam is not None else "nan",
            f"{float(X_cam[1]):.6f}" if X_cam is not None else "nan",
            f"{float(X_cam[2]):.6f}" if X_cam is not None else "nan",
            f"{d_norm:.6f}",
        ])
        self._csv_file.flush()

    # ============================================================
    # CameraInfo -> intrinsics + baseline
    # ============================================================
    def left_info_callback(self, msg: CameraInfo):
        self.fx, self.fy, self.cx, self.cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        self.left_info_received = True
        self._try_start_sync()

    def right_info_callback(self, msg: CameraInfo):
        # baseline da TF fra frame destro e sinistro
        try:
            tf = self.tf_buffer.lookup_transform(
                "omnicar/rgbd_camera_frame_right",
                "omnicar/rgbd_camera_frame_left",
                rclpy.time.Time(),
            )
            self.baseline = abs(float(tf.transform.translation.y))
            self.right_info_received = True
            self._try_start_sync()
        except Exception as e:
            self.get_logger().warn(f"TF baseline error: {e}")

    def _try_start_sync(self):
        if self._sync_started:
            return
        if (self.left_info_received and self.right_info_received and
                (self.fx is not None) and (self.baseline is not None)):
            # stop CameraInfo subs (optional)
            try:
                self.destroy_subscription(self.left_info_sub)
                self.destroy_subscription(self.right_info_sub)
            except Exception:
                pass

            sync = ApproximateTimeSynchronizer(
                [self.left_img_sub, self.right_img_sub],
                queue_size=int(self.get_parameter("sync_queue").value),
                slop=float(self.get_parameter("sync_slop").value),
            )
            sync.registerCallback(self.synced_callback)
            self._sync_started = True
            self.get_logger().info(
                f"Sync avviato | fx={self.fx:.1f} fy={self.fy:.1f} cx={self.cx:.1f} cy={self.cy:.1f} baseline={self.baseline:.4f}"
            )

    # ============================================================
    # YOLO detection (stile tuo YoloIBVS)
    # ============================================================
    def _yolo_best_box(self, bgr_img: np.ndarray):
        """
        Return:
          best_box = (x1,y1,x2,y2,conf) oppure None
          all_boxes: lista di (x1,y1,x2,y2,conf)
        """
        res = self.model.predict(bgr_img, verbose=False, conf=self.conf_threshold)
        if (not res) or (res[0].boxes is None) or (len(res[0].boxes) == 0):
            return None, []

        xyxy = res[0].boxes.xyxy.cpu().numpy()
        confs = res[0].boxes.conf.cpu().numpy()

        all_boxes = []
        for (x1, y1, x2, y2), c in zip(xyxy, confs):
            all_boxes.append((float(x1), float(y1), float(x2), float(y2), float(c)))

        i_best = int(np.argmax(confs))
        x1, y1, x2, y2 = xyxy[i_best]
        c_best = float(confs[i_best])
        best = (float(x1), float(y1), float(x2), float(y2), c_best)
        return best, all_boxes

    @staticmethod
    def _box_center(box):
        x1, y1, x2, y2, c = box
        return 0.5 * (x1 + x2), 0.5 * (y1 + y2), float(c)

    @staticmethod
    def _box_area_px2(box):
        x1, y1, x2, y2, _ = box
        return float(max(0.0, (x2 - x1)) * max(0.0, (y2 - y1)))

    def _annotate_img(self, img, box):
        x1, y1, x2, y2, c = box
        u, v, _ = self._box_center(box)
        out = img.copy()
        cv2.rectangle(out, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
        cv2.circle(out, (int(u), int(v)), 5, (0, 0, 255), -1)
        cv2.putText(out, f"{c:.2f}", (int(x1), max(20, int(y1) - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        return out

    # ============================================================
    # Pairing (come prima)
    # ============================================================
    @staticmethod
    def _pair_cost(a, b):
        x1L, y1L, x2L, y2L, _ = a
        x1R, y1R, x2R, y2R, _ = b

        cLx = (x1L + x2L) / 2
        cLy = (y1L + y2L) / 2
        cRx = (x1R + x2R) / 2
        cRy = (y1R + y2R) / 2

        # disparità positiva (Left più a destra)
        if cLx <= cRx:
            return np.inf

        return (
            2 * ((y1L - y1R) ** 2 + (y2L - y2R) ** 2) +
            1 * ((cLx - cRx) ** 2)
        )

    @staticmethod
    def _greedy_assign(C, thr):
        C = C.copy()
        pairs = []
        while True:
            i, j = np.unravel_index(np.argmin(C), C.shape)
            if (not np.isfinite(C[i, j])) or (C[i, j] > thr):
                break
            pairs.append((i, j))
            C[i, :] = np.inf
            C[:, j] = np.inf
        return pairs

    # ============================================================
    # Template refine (LR) + epipolar fallback
    # ============================================================
    def _refine_pair_template(self, frame_left, frame_right, boxL, boxR):
        h, w, _ = frame_left.shape
        x1L, y1L, x2L, y2L, _ = boxL
        x1R, y1R, x2R, y2R, _ = boxR

        cxL = (x1L + x2L) / 2
        cyL = (y1L + y2L) / 2
        cxR = (x1R + x2R) / 2
        cyR = (y1R + y2R) / 2

        bw = x2L - x1L
        bh = y2L - y1L

        hw = max(5, int(0.25 * bw))
        hh = max(5, int(0.25 * bh))

        x1t = int(max(0, cxL - hw))
        x2t = int(min(w, cxL + hw))
        y1t = int(max(0, cyL - hh))
        y2t = int(min(h, cyL + hh))

        template = frame_left[y1t:y2t, x1t:x2t]
        th, tw = template.shape[:2]
        if th < 5 or tw < 5:
            return None

        x1s = int(max(0, cxR - 2 * hw))
        x2s = int(min(w, cxR + 2 * hw))
        y1s = int(max(0, cyR - 2 * hh))
        y2s = int(min(h, cyR + 2 * hh))

        roi = frame_right[y1s:y2s, x1s:x2s]
        if roi.shape[0] < th or roi.shape[1] < tw:
            return None

        res = cv2.matchTemplate(roi, template, cv2.TM_CCOEFF_NORMED)
        _, maxval, _, maxloc = cv2.minMaxLoc(res)
        if maxval < 0.4:
            return None

        mx, my = maxloc
        uR = x1s + mx + tw / 2.0
        vR = y1s + my + th / 2.0

        uL = (x1t + x2t) / 2.0
        vL = (y1t + y2t) / 2.0

        return (uL, vL, uR, vR, float(maxval))

    def _refine_epipolar_left_only(self, frame_left, frame_right, boxL):
        h, w, _ = frame_left.shape
        x1L, y1L, x2L, y2L, _ = boxL

        cxL = (x1L + x2L) / 2.0
        cyL = (y1L + y2L) / 2.0

        bw = x2L - x1L
        bh = y2L - y1L

        hw = max(5, int(0.25 * bw))
        hh = max(5, int(0.25 * bh))

        x1t = int(max(0, cxL - hw))
        x2t = int(min(w, cxL + hw))
        y1t = int(max(0, cyL - hh))
        y2t = int(min(h, cyL + hh))

        template = frame_left[y1t:y2t, x1t:x2t]
        th, tw = template.shape[:2]
        if th < 5 or tw < 5:
            return None

        band_h = int(self.get_parameter("epi_band_half_height_px").value)
        y1s = int(max(0, cyL - band_h))
        y2s = int(min(h, cyL + band_h))

        min_disp = float(self.get_parameter("min_disparity_px").value)
        max_disp = float(self.get_parameter("max_disparity_px").value)

        uL_center = float(cxL)
        x_min = int(max(0, (uL_center - max_disp) - tw / 2.0))
        x_max = int(min(w, (uL_center - min_disp) + tw / 2.0))
        if x_max <= x_min + tw:
            return None

        roi = frame_right[y1s:y2s, x_min:x_max]
        if roi.shape[0] < th or roi.shape[1] < tw:
            return None

        res = cv2.matchTemplate(roi, template, cv2.TM_CCOEFF_NORMED)
        _, maxval, _, maxloc = cv2.minMaxLoc(res)

        thr = float(self.get_parameter("epi_match_thresh").value)
        if maxval < thr:
            return None

        mx, my = maxloc
        uR = x_min + mx + tw / 2.0
        vR = y1s + my + th / 2.0

        uL = (x1t + x2t) / 2.0
        vL = (y1t + y2t) / 2.0

        return (uL, vL, uR, vR, float(maxval))

    def _refine_epipolar_right_only(self, frame_left, frame_right, boxR):
        h, w, _ = frame_right.shape
        x1R, y1R, x2R, y2R, _ = boxR

        cxR = (x1R + x2R) / 2.0
        cyR = (y1R + y2R) / 2.0

        bw = x2R - x1R
        bh = y2R - y1R

        hw = max(5, int(0.25 * bw))
        hh = max(5, int(0.25 * bh))

        x1t = int(max(0, cxR - hw))
        x2t = int(min(w, cxR + hw))
        y1t = int(max(0, cyR - hh))
        y2t = int(min(h, cyR + hh))

        template = frame_right[y1t:y2t, x1t:x2t]
        th, tw = template.shape[:2]
        if th < 5 or tw < 5:
            return None

        band_h = int(self.get_parameter("epi_band_half_height_px").value)
        y1s = int(max(0, cyR - band_h))
        y2s = int(min(h, cyR + band_h))

        min_disp = float(self.get_parameter("min_disparity_px").value)
        max_disp = float(self.get_parameter("max_disparity_px").value)

        uR_center = float(cxR)
        x_min = int(max(0, (uR_center + min_disp) - tw / 2.0))
        x_max = int(min(w, (uR_center + max_disp) + tw / 2.0))
        if x_max <= x_min + tw:
            return None

        roi = frame_left[y1s:y2s, x_min:x_max]
        if roi.shape[0] < th or roi.shape[1] < tw:
            return None

        res = cv2.matchTemplate(roi, template, cv2.TM_CCOEFF_NORMED)
        _, maxval, _, maxloc = cv2.minMaxLoc(res)

        thr = float(self.get_parameter("epi_match_thresh").value)
        if maxval < thr:
            return None

        mx, my = maxloc
        uL = x_min + mx + tw / 2.0
        vL = y1s + my + th / 2.0

        uR = (x1t + x2t) / 2.0
        vR = (y1t + y2t) / 2.0

        return (uL, vL, uR, vR, float(maxval))

    # ============================================================
    # Triangulation + checks
    # ============================================================
    def _triangulate_checked(self, P_left, P_right, uL, vL, uR, vR):
        disp = float(uL - uR)
        min_disp = float(self.get_parameter("min_disparity_px").value)
        if disp <= min_disp:
            return None, "disp_too_small"

        X4 = cv2.triangulatePoints(
            P_left, P_right,
            np.array([[uL], [vL]], dtype=float),
            np.array([[uR], [vR]], dtype=float),
        )
        if abs(float(X4[3, 0])) < 1e-6:
            return None, "w_near_zero"

        X = (X4[:3] / X4[3]).reshape(3)
        if not np.isfinite(X).all():
            return None, "nan_or_inf"
        if float(X[2]) <= 0.0:
            return None, "behind_camera_z_le_0"

        max_z = float(self.get_parameter("max_depth_z_m").value)
        if float(X[2]) > max_z:
            return None, "too_far_z"

        d_norm = float(np.linalg.norm(X))
        min_range_m = float(self.get_parameter("min_range_m").value)
        log_near = bool(self.get_parameter("log_near_rejects").value)
        if min_range_m > 0.0 and d_norm < min_range_m:
            if log_near:
                self.get_logger().warn(f"[NEAR-REJECT] d_norm={d_norm:.3f} < min_range_m={min_range_m:.3f}")
            return None, "too_close_norm"

        return X, "ok"

    # ============================================================
    # Stability
    # ============================================================
    def _is_pose_stable(self, key, new_pos: np.ndarray) -> bool:
        hist = self.pose_history[key]
        hist.append(new_pos)
        if len(hist) < 2:
            return False
        centroid = np.mean(hist, axis=0)
        return np.max([np.linalg.norm(p - centroid) for p in hist]) < self.acceptance_threshold

    # ============================================================
    # Main synced callback
    # ============================================================
    def synced_callback(self, left_msg: Image, right_msg: Image):
        self._frame_count += 1
        now_wall = time.time()

        if None in [self.fx, self.fy, self.cx, self.cy, self.baseline]:
            self.get_logger().warn("[SKIP] intrinsics/baseline missing.")
            return

        # camera matrices
        P_left = np.array([[self.fx, 0, self.cx, 0],
                           [0, self.fy, self.cy, 0],
                           [0, 0, 1, 0]], float)
        P_right = np.array([[self.fx, 0, self.cx, -self.fx * self.baseline],
                            [0, self.fy, self.cy, 0],
                            [0, 0, 1, 0]], float)

        # decode images
        frame_left = self.bridge.imgmsg_to_cv2(left_msg, "bgr8")
        frame_right = self.bridge.imgmsg_to_cv2(right_msg, "bgr8")

        # YOLO inference per-side
        t0 = time.time()
        best_L, boxes_L = self._yolo_best_box(frame_left)
        best_R, boxes_R = self._yolo_best_box(frame_right)
        inf_dt = time.time() - t0

        # debug YOLO log
        if bool(self.get_parameter("debug_yolo").value):
            maxn = int(self.get_parameter("debug_max_confs_print").value)
            confs_L = [f"{b[4]:.2f}" for b in boxes_L[:maxn]] if boxes_L else []
            confs_R = [f"{b[4]:.2f}" for b in boxes_R[:maxn]] if boxes_R else []
            self.get_logger().info(
                f"[YOLO] inf={inf_dt:.3f}s | left_boxes={len(boxes_L)} confs={confs_L} | right_boxes={len(boxes_R)} confs={confs_R}"
            )

        # Publish per-side debug topics (annotated images + feature_left/right)
        if best_L is not None:
            uL, vL, cL = self._box_center(best_L)
            imgA = self._annotate_img(frame_left, best_L)
            msgA = self.bridge.cv2_to_imgmsg(imgA, "bgr8")
            msgA.header = left_msg.header
            self.pub_img_L.publish(msgA)

            p = PointStamped()
            p.header = left_msg.header
            p.point.x = float(uL)
            p.point.y = float(vL)
            p.point.z = float(cL)
            self.pub_feat_L.publish(p)

            self.pub_conf_left.publish(Float32(data=float(cL)))

            # /yolo_conf_area (convenzione planner)
            areaL = self._box_area_px2(best_L)
            sL = float(math.sqrt(areaL)) if areaL > 0.0 else float("nan")
            pa = PointStamped()
            pa.header = left_msg.header
            pa.point.x = float(areaL)   # area px^2
            pa.point.y = float(cL)      # conf left
            pa.point.z = float(sL)      # opzionale (sqrt area)
            self.pub_conf_area.publish(pa)
        else:
            # pubblica immagine raw (opzionale) -> qui evito spam
            pass

        if best_R is not None:
            uR, vR, cR = self._box_center(best_R)
            imgA = self._annotate_img(frame_right, best_R)
            msgA = self.bridge.cv2_to_imgmsg(imgA, "bgr8")
            msgA.header = right_msg.header
            self.pub_img_R.publish(msgA)

            p = PointStamped()
            p.header = right_msg.header
            p.point.x = float(uR)
            p.point.y = float(vR)
            p.point.z = float(cR)
            self.pub_feat_R.publish(p)

            self.pub_conf_right.publish(Float32(data=float(cR)))

        # Save debug images (optional)
        if self.save_debug_images and (self._frame_count % self.save_every_n == 0):
            try:
                if best_L is not None:
                    cv2.imwrite(os.path.join(self.save_dir, f"L_{self._frame_count:06d}.png"),
                                self._annotate_img(frame_left, best_L))
                if best_R is not None:
                    cv2.imwrite(os.path.join(self.save_dir, f"R_{self._frame_count:06d}.png"),
                                self._annotate_img(frame_right, best_R))
            except Exception as e:
                self.get_logger().warn(f"save_debug_images failed: {e}")

        # /yolo_detected (FSM)
        any_det = (len(boxes_L) > 0) or (len(boxes_R) > 0)
        publish_every = bool(self.get_parameter("publish_detected_every_frame").value)
        if publish_every:
            self.yolo_event_pub.publish(Bool(data=bool(any_det)))
            self._detected_state = bool(any_det)
        else:
            new_state = bool(any_det)
            if new_state != self._detected_state:
                self.yolo_event_pub.publish(Bool(data=new_state))
                self._detected_state = new_state
                if new_state:
                    dt = now_wall - self._last_yolo_event_wall
                    self._last_yolo_event_wall = now_wall
                    self.get_logger().warn(f"[YOLO EVENT] rising edge | Δt={dt*1000:.1f} ms")

        if not any_det:
            if bool(self.get_parameter("debug_skip").value):
                self.get_logger().info("[SKIP] Missing detections: left=0 right=0")
            self._cleanup_tracks(now_wall)
            return

        # Publish /yolo_feature (default: best left center)
        # (se poi troviamo refined stereo match, ripubblichiamo refined feature)
        if best_L is not None:
            uL_det, vL_det, _ = self._box_center(best_L)
            feat = PointStamped()
            feat.header.stamp = left_msg.header.stamp
            feat.header.frame_id = "omnicar/rgbd_camera_frame_left"
            feat.point.x = float(uL_det)
            feat.point.y = float(vL_det)
            feat.point.z = 0.0
            self.pub_yolo_feature.publish(feat)

        # --- stereo publish logic ---
        reason_counts = defaultdict(int)
        any_published = False

        pair_thr = float(self.get_parameter("pair_cost_thr").value)

        # CASE 1: both sides have boxes -> greedy pairing + template refine
        if boxes_L and boxes_R:
            C = np.zeros((len(boxes_L), len(boxes_R)), dtype=float)
            for iL in range(len(boxes_L)):
                for jR in range(len(boxes_R)):
                    C[iL, jR] = self._pair_cost(boxes_L[iL], boxes_R[jR])

            pairs = self._greedy_assign(C, pair_thr)
            if not pairs:
                reason_counts["no_valid_pairs_cost"] += 1

            ros_time_s = stamp_to_ros_time_s(left_msg.header.stamp)
            frame_id = left_msg.header.frame_id if left_msg.header.frame_id else "unknown"

            for k, (iL, jR) in enumerate(pairs):
                refined = self._refine_pair_template(frame_left, frame_right, boxes_L[iL], boxes_R[jR])
                if refined is None:
                    reason_counts["template_failed_LR"] += 1
                    continue

                uL, vL, uR, vR, score = refined

                # publish refined feature (left frame)
                feat_ref = PointStamped()
                feat_ref.header.stamp = left_msg.header.stamp
                feat_ref.header.frame_id = "omnicar/rgbd_camera_frame_left"
                feat_ref.point.x = float(uL)
                feat_ref.point.y = float(vL)
                feat_ref.point.z = 0.0
                self.pub_yolo_feature.publish(feat_ref)

                X, reason = self._triangulate_checked(P_left, P_right, uL, vL, uR, vR)
                if X is None:
                    reason_counts[reason] += 1
                    continue

                key = ("stereo", k)
                self.last_seen[key] = now_wall
                if not self._is_pose_stable(key, X):
                    reason_counts["unstable"] += 1
                    continue

                disp = float(uL - uR)
                if bool(self.get_parameter("debug_match").value):
                    self.get_logger().info(
                        f"[STEREO] stable | L=({uL:.1f},{vL:.1f}) R=({uR:.1f},{vR:.1f}) "
                        f"disp={disp:.1f} score={score:.2f} | Xcam=({X[0]:.3f},{X[1]:.3f},{X[2]:.3f})"
                    )

                # camera-frame pose (tua convenzione)
                pose_cam = PoseStamped()
                pose_cam.header.stamp = left_msg.header.stamp
                pose_cam.header.frame_id = "omnicar/rgbd_camera_frame_left"
                pose_cam.pose.position.x = float(X[2])
                pose_cam.pose.position.y = -float(X[0])
                pose_cam.pose.position.z = -float(X[1])
                pose_cam.pose.orientation.w = 1.0

                if bool(self.get_parameter("debug_publish_cam").value):
                    self.get_logger().info(
                        f"[PUBLISH CAM] /yolo_pose_cam x={pose_cam.pose.position.x:.3f} "
                        f"y={pose_cam.pose.position.y:.3f} z={pose_cam.pose.position.z:.3f}"
                    )

                self.pose_pub_cam.publish(pose_cam)
                any_published = True

                # CSV log (per-pair)
                aL = self._box_area_px2(boxes_L[iL])
                aR = self._box_area_px2(boxes_R[jR])
                sL = float(math.sqrt(aL)) if aL > 0.0 else float("nan")
                sR = float(math.sqrt(aR)) if aR > 0.0 else float("nan")
                cL = float(boxes_L[iL][4])
                cR = float(boxes_R[jR][4])

                self._csv_log(
                    ros_time_s=ros_time_s, frame_id=frame_id,
                    conf_left=cL, area_left=aL, s_left=sL,
                    conf_right=cR, area_right=aR, s_right=sR,
                    uL=float(uL), vL=float(vL), uR=float(uR), vR=float(vR),
                    X_cam=X
                )

                # map transform
                try:
                    T = self.tf_buffer.lookup_transform("map", pose_cam.header.frame_id, pose_cam.header.stamp)
                    pose_map = tf2_geometry_msgs.do_transform_pose_stamped(pose_cam, T)
                    self.pose_pub_map.publish(pose_map)
                except Exception as e:
                    reason_counts["tf_error"] += 1
                    self.get_logger().warn(f"TF map transform failed: {e}")

        # CASE 2: only LEFT boxes -> epipolar fallback
        elif boxes_L and (not boxes_R):
            if not bool(self.get_parameter("enable_epipolar_fallback").value):
                reason_counts["epi_disabled"] += 1
            else:
                refined = self._refine_epipolar_left_only(frame_left, frame_right, best_L)
                if refined is None:
                    reason_counts["epi_template_failed"] += 1
                else:
                    uL, vL, uR, vR, score = refined
                    X, reason = self._triangulate_checked(P_left, P_right, uL, vL, uR, vR)
                    if X is None:
                        reason_counts[reason] += 1
                    else:
                        key = ("epiL", 0)
                        self.last_seen[key] = now_wall
                        if self._is_pose_stable(key, X):
                            pose_cam = PoseStamped()
                            pose_cam.header.stamp = left_msg.header.stamp
                            pose_cam.header.frame_id = "omnicar/rgbd_camera_frame_left"
                            pose_cam.pose.position.x = float(X[2])
                            pose_cam.pose.position.y = -float(X[0])
                            pose_cam.pose.position.z = -float(X[1])
                            pose_cam.pose.orientation.w = 1.0
                            self.pose_pub_cam.publish(pose_cam)
                            any_published = True
                            try:
                                T = self.tf_buffer.lookup_transform("map", pose_cam.header.frame_id, pose_cam.header.stamp)
                                pose_map = tf2_geometry_msgs.do_transform_pose_stamped(pose_cam, T)
                                self.pose_pub_map.publish(pose_map)
                            except Exception as e:
                                reason_counts["tf_error"] += 1
                                self.get_logger().warn(f"TF map transform failed: {e}")
                        else:
                            reason_counts["unstable"] += 1

        # CASE 3: only RIGHT boxes -> epipolar fallback mirror
        elif boxes_R and (not boxes_L):
            if not bool(self.get_parameter("enable_epipolar_fallback").value):
                reason_counts["epi_disabled"] += 1
            else:
                refined = self._refine_epipolar_right_only(frame_left, frame_right, best_R)
                if refined is None:
                    reason_counts["epiR_template_failed"] += 1
                else:
                    uL, vL, uR, vR, score = refined
                    X, reason = self._triangulate_checked(P_left, P_right, uL, vL, uR, vR)
                    if X is None:
                        reason_counts[reason] += 1
                    else:
                        key = ("epiR", 0)
                        self.last_seen[key] = now_wall
                        if self._is_pose_stable(key, X):
                            pose_cam = PoseStamped()
                            pose_cam.header.stamp = left_msg.header.stamp
                            pose_cam.header.frame_id = "omnicar/rgbd_camera_frame_left"
                            pose_cam.pose.position.x = float(X[2])
                            pose_cam.pose.position.y = -float(X[0])
                            pose_cam.pose.position.z = -float(X[1])
                            pose_cam.pose.orientation.w = 1.0
                            self.pose_pub_cam.publish(pose_cam)
                            any_published = True
                            try:
                                T = self.tf_buffer.lookup_transform("map", pose_cam.header.frame_id, pose_cam.header.stamp)
                                pose_map = tf2_geometry_msgs.do_transform_pose_stamped(pose_cam, T)
                                self.pose_pub_map.publish(pose_map)
                            except Exception as e:
                                reason_counts["tf_error"] += 1
                                self.get_logger().warn(f"TF map transform failed: {e}")
                        else:
                            reason_counts["unstable"] += 1

        if (not any_published) and bool(self.get_parameter("debug_frame_summary").value):
            self.get_logger().info(
                f"[FRAME DEBUG] no pose published | reasons={dict(reason_counts)} | boxesL={len(boxes_L)} boxesR={len(boxes_R)}"
            )

        self._cleanup_tracks(now_wall)

    def _cleanup_tracks(self, now_wall: float):
        to_del = [k for k, t in self.last_seen.items() if (now_wall - t) > self.timeout_seconds]
        for k in to_del:
            self.pose_history.pop(k, None)
            self.last_seen.pop(k, None)

    def destroy_node(self):
        try:
            if self._csv_file is not None:
                self._csv_file.flush()
                self._csv_file.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = YoloIBVSStereo()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
