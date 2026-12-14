#!/usr/bin/env python3
"""
strawberry_viewer_node.py — RViz2 visualization node for strawberry segmentation.

How this node works end-to-end:
  1) Subscribes to two ROS 2 topics published by `zed_strawberry_detector.py`:
       - `/strawberry/image_raw`  : raw camera frames from the ZED left lens.
       - `/detector/strawberries` : list of detected strawberries, where each item
         contains `class_id`, `class_name`, `confidence`, `bbox_cx/cy/w/h`,
         and a cropped binary segmentation mask (`mask`).
  2) Whenever a newdetection message arrives (`det_cb`), stores the list in memory
     along with a timestamp so we know how fresh it is.
  3) Whenever a new camera image arrives (`image_cb`):
       - Converts the ROS Image message into a standard 3-channel OpenCV BGR image.
       - Checks that the latest detections are not stale (older than `det_timeout`).
       - Draws the semi-transparent colored segmentation area + outer contour line
         for every strawberry.
       - Draws the rectangular bounding box and a dark-backed text label showing
         `<class_name> <confidence>` (e.g. `ripe_strawberry 0.94`).
       - Draws a small status bar (HUD) in the top-left corner with strawberry count
         and smoothed FPS.
       - Publishes the annotated image on `/strawberry/debug_image` so you can view
         it live in RViz2 (`Add -> By topic -> /strawberry/debug_image -> Image`).
"""

import time
import cv2
import numpy as np
import rclpy
import math
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from strawberry.msg import StrawberryDetectionArray


# Color palette for each strawberry class.
# Important OpenCV detail: OpenCV stores colors in BGR order (Blue, Green, Red),
# NOT RGB! For example, (0, 230, 0) is bright green, and (0, 180, 255) is orange.
CLASS_COLORS = {
    0: (0, 180, 255),    # half_ripe_strawberry   -> orange
    1: (0, 230, 0),      # ripe_strawberry        -> bright green
    2: (255, 200, 0),    # unripe_strawberry      -> cyan / light blue
    3: (255, 0, 255),    # ripe_with_wasp_sticker -> magenta
}
# Fallback yellow color if an unexpected class ID is ever received:
DEFAULT_COLOR = (0, 255, 255)


class StrawberryViewerNode(Node):
    """ROS 2 viewer node that draws bounding boxes, segmentation masks, class names,
    and confidence scores onto the ZED camera stream for RViz2 inspection.
    """

    def __init__(self):
        super().__init__("strawberry_viewer")

        # `CvBridge` translates ROS `sensor_msgs/Image` messages <-> OpenCV NumPy arrays.
        self.bridge = CvBridge()

        # ── Declare and read configurable ROS 2 parameters ───────────────────
        self.enable_ros_logs = bool(self.declare_parameter("enable_ros_logs", True).value)
        self.image_topic = str(
            self.declare_parameter("image_topic", "/strawberry/image_raw").value
        )
        self.detections_topic = str(
            self.declare_parameter("detections_topic", "/detector/strawberries").value
        )
        self.debug_image_topic = str(
            self.declare_parameter("debug_image_topic", "/strawberry/debug_image").value
        )
        # `mask_alpha` controls transparency of the colored segmentation fill:
        # 0.0 = completely transparent, 0.40 = 40% tint + 60% real camera pixels, 1.0 = solid.
        self.mask_alpha = float(self.declare_parameter("mask_alpha", 0.40).value)
        # `det_timeout` (seconds): if the detector node stops or crashes, we stop
        # drawing old frozen detections after 0.50 s instead of leaving "ghost" boxes.
        self.det_timeout = float(self.declare_parameter("det_timeout", 0.50).value)
        # `exclusive_output`: checks on startup that another viewer node isn't already
        # publishing on `/strawberry/debug_image` (two publishers cause RViz flicker).
        self.exclusive_output = bool(self.declare_parameter("exclusive_output", True).value)

        # Runtime state variables updated by the ROS callbacks below:
        self.detections = []          # Latest list of StrawberryDetection objects
        self.last_det_time = 0.0      # Monotonic clock time when `detections` last arrived
        self.last_frame_time = 0.0    # Monotonic clock time of previous camera frame (for FPS)
        self.fps_ema = 0.0            # Smoothed frame-per-second estimate shown in HUD
        self.publish_enabled = True

        # Use `BEST_EFFORT` + `KEEP_LAST` depth=1 to match `zed_strawberry_detector.py`.
        # In ROS 2, a RELIABLE subscriber cannot connect to a BEST_EFFORT publisher!
        # Using BEST_EFFORT depth=1 also ensures RViz always shows the freshest frame.
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Register callbacks: ROS 2 will automatically invoke `self.image_cb` whenever
        # a camera image arrives, and `self.det_cb` whenever detections arrive.
        self.create_subscription(Image, self.image_topic, self.image_cb, sensor_qos)
        self.create_subscription(
            StrawberryDetectionArray, self.detections_topic, self.det_cb, sensor_qos
        )

        # Safety check against duplicate viewer nodes running in two terminals at once:
        if self.exclusive_output:
            existing_publishers = self.get_publishers_info_by_topic(self.debug_image_topic)
            if existing_publishers:
                self.publish_enabled = False
                if self.enable_ros_logs:
                    self.get_logger().error(
                        f"Not publishing {self.debug_image_topic}: another viewer is already "
                        f"active ({len(existing_publishers)} publisher(s))."
                    )

        # Create the output image publisher that RViz2 subscribes to:
        self.pub = (
            self.create_publisher(Image, self.debug_image_topic, 1)
            if self.publish_enabled
            else None
        )
        if self.enable_ros_logs:
            self.get_logger().info(
                f"Strawberry viewer started — view {self.debug_image_topic} in RViz2"
            )

    def det_cb(self, msg: StrawberryDetectionArray):
        """Callback triggered whenever `/detector/strawberries` receives a message.

        Stores the array of `StrawberryDetection` items (could be empty `[]` when no
        strawberries are in view, which clears the screen) and records `time.monotonic()`.
        We use `time.monotonic()` instead of wall-clock `time.time()` because monotonic
        time never jumps backward if NTP adjusts the system clock.
        """
        self.detections = list(msg.detections)
        self.last_det_time = time.monotonic()

    def _draw_segmentation_mask(self, frame: np.ndarray, det, color, h: int, w: int):
        """Draw one strawberry's segmentation area (filled tint + outer contour) onto `frame`.

        Parameters:
          - `frame`: full camera image (`shape = (h, w, 3)`, BGR uint8), modified in-place.
          - `det`  : single `StrawberryDetection` message containing `bbox_cx, bbox_cy,
                     bbox_w, bbox_h` and `mask` (a `mono8` image cropped to that bbox).
          - `color`: `(B, G, R)` tuple for this strawberry's class.
          - `h, w` : height and width of `frame` in pixels.

        How it works step-by-step:
          1) Recover the integer top-left corner `(rx, ry)` and size `(rw, rh)` directly
             from `(bbox_cx, bbox_cy, bbox_w, bbox_h)`:
               `rx = bbox_cx - bbox_w / 2`, `ry = bbox_cy - bbox_h / 2`,
             and clamp them inside the image boundaries `[0..w, 0..h]`.
          2) Convert `det.mask` from a ROS `sensor_msgs/Image` into a 2D NumPy uint8
             array `mask` (`0` = background pixel, `255` = pixel belonging to the strawberry).
          3) If `mask` dimensions differ from `(rh, rw)` (e.g. clipped at an image border),
             resize `mask` with `INTER_NEAREST` to keep sharp 0/255 values.
          4) Build a boolean mask `fg = (mask > 0)` selecting only the strawberry pixels.
          5) Take a NumPy view `roi = frame[ry:ry+rh, rx:rx+rw]` of that bbox patch on the
             camera image. Because `roi` is a *view* (not a copy), modifying `roi[fg]`
             directly updates the pixels inside `frame`:
               `new_pixel = original_pixel * (1 - alpha) + class_color * alpha`.
          6) Run `cv2.findContours` on `mask` (`RETR_EXTERNAL` grabs outer boundaries;
             `CHAIN_APPROX_SIMPLE` compresses straight segments) and `cv2.drawContours`
             on `roi` to draw a clean 2-pixel outline around the exact segmented shape.
        """
        x1 = int(round(det.bbox_cx - det.bbox_w * 0.5))
        y1 = int(round(det.bbox_cy - det.bbox_h * 0.5))
        x2 = int(round(det.bbox_cx + det.bbox_w * 0.5))
        y2 = int(round(det.bbox_cy + det.bbox_h * 0.5))

        rx = max(0, min(w, x1))
        ry = max(0, min(h, y1))
        rw = max(0, min(w, x2) - rx)
        rh = max(0, min(h, y2) - ry)
        if rw <= 0 or rh <= 0 or len(det.mask.data) == 0:
            return

        try:
            mask = self.bridge.imgmsg_to_cv2(det.mask, "mono8")
        except Exception:
            return

        if mask.shape[0] != rh or mask.shape[1] != rw:
            mask = cv2.resize(mask, (rw, rh), interpolation=cv2.INTER_NEAREST)

        fg = mask > 0
        if not np.any(fg):
            return

        # Alpha-blend colored fill onto foreground strawberry pixels only:
        roi = frame[ry:ry + rh, rx:rx + rw]
        alpha = max(0.0, min(1.0, self.mask_alpha))
        color_arr = np.array(color, dtype=np.float32)
        roi[fg] = (roi[fg].astype(np.float32) * (1.0 - alpha) + color_arr * alpha).astype(
            np.uint8
        )

        # Draw solid contour around the segmented area so the boundary stands out clearly:
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            cv2.drawContours(roi, contours, -1, color, 2, lineType=cv2.LINE_AA)

    def image_cb(self, msg: Image):
        """Callback triggered on every camera frame from `/strawberry/image_raw`.

        Converts the image to OpenCV BGR, overlays all fresh strawberry masks,
        bounding boxes, `<class_name> <confidence>` labels, and top-left FPS/count HUD,
        then publishes the result on `/strawberry/debug_image` for RViz2.
        """
        # 1) Convert incoming ROS image to a 3-channel BGR NumPy array.
        #    ZED publishes 4-channel `bgra8`; `imgmsg_to_cv2(..., "bgr8")` normally
        #    strips the alpha channel directly, with an explicit `bgra8 -> BGR` fallback
        #    in case a platform's cv_bridge build rejects direct bgra8->bgr8 conversion.
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            try:
                frame = self.bridge.imgmsg_to_cv2(msg, "bgra8")
                frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
            except Exception as e:
                if self.enable_ros_logs:
                    self.get_logger().warn(
                        f"Image conversion failed: {e}", throttle_duration_sec=5.0
                    )
                return

        # Copy the array so we never mutate shared underlying ROS message memory.
        frame = frame.copy()
        h, w = frame.shape[:2]
        now_mono = time.monotonic()

        # 2) Compute smoothed FPS using an Exponential Moving Average (EMA):
        #    instantaneous `1 / dt` jumps around slightly from frame to frame, so
        #    `0.9 * old_fps + 0.1 * inst_fps` produces a steady, readable FPS number.
        if self.last_frame_time > 0.0:
            dt = now_mono - self.last_frame_time
            if dt > 1e-4:
                inst_fps = 1.0 / dt
                self.fps_ema = (
                    inst_fps if self.fps_ema <= 0.0 else 0.9 * self.fps_ema + 0.1 * inst_fps
                )
        self.last_frame_time = now_mono

        # 3) Check whether cached detections are still fresh (arrived within `det_timeout`).
        det_fresh = (
            self.last_det_time > 0.0
            and (now_mono - self.last_det_time) <= self.det_timeout
        )
        active_dets = self.detections if det_fresh else []

        # 4) Pass 1 — Draw all segmentation masks FIRST.
        #    Why two separate loops? If two strawberries are right next to each other,
        #    drawing all semi-transparent masks first prevents a neighbor's mask tint
        #    from washing out or covering the bounding box and text label of the first one.
        for det in active_dets:
            color = CLASS_COLORS.get(int(det.class_id), DEFAULT_COLOR)
            self._draw_segmentation_mask(frame, det, color, h, w)

        # 5) Pass 2 — Draw bounding box + `<class_name> <confidence>` label on top.
        for det in active_dets:
            color = CLASS_COLORS.get(int(det.class_id), DEFAULT_COLOR)

            # Convert center-format bbox `(bbox_cx, bbox_cy, bbox_w, bbox_h)` to
            # top-left `(x1, y1)` and bottom-right `(x2, y2)` corners, clamped to frame.
            x1 = max(0, min(w - 1, int(round(det.bbox_cx - det.bbox_w * 0.5))))
            y1 = max(0, min(h - 1, int(round(det.bbox_cy - det.bbox_h * 0.5))))
            x2 = max(0, min(w - 1, int(round(det.bbox_cx + det.bbox_w * 0.5))))
            y2 = max(0, min(h - 1, int(round(det.bbox_cy + det.bbox_h * 0.5))))

            # Draw 2-pixel-thick bounding box rectangle:
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)

            # Build text string with class name and 2-decimal confidence (e.g. "0.93"):
            label = f"{det.class_name} {det.confidence:.2f} {det.dist:.2f}m"

            # Measure exact pixel width `tw` and height `th` of `label` so we can size
            # a black background box behind it and prevent text from running offscreen:
            # - `lx` shifts left if `x1 + tw` would go past the right edge `w`.
            # - `ly` normally sits just above `y1` (`y1 - 6`), or flips inside the top
            #   of the box (`y1 + th + 10`) if the strawberry touches the top edge `y=0`.
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 2, 1)
            lx = max(0, min(x1, max(0, w - tw - 8)))
            ly = y1 - 6 if y1 >= th + 10 else min(h - 6, y1 + th + 10)

            # Filled black rectangle (`thickness = -1` means filled in OpenCV) for contrast:
            cv2.rectangle(
                frame, (lx, ly - th - 4), (lx + tw + 6, ly + 4), (0, 0, 0), -1
            )
            # Anti-aliased (`LINE_AA`) colored text on top of the black badge:
            cv2.putText(
                frame,
                label,
                (lx + 3, ly),
                cv2.FONT_HERSHEY_SIMPLEX,
                2,
                color,
                1,
                cv2.LINE_AA,
            )

        # 6) Pass 3 — Draw top-left HUD bar summarizing detection count & live FPS.
        if det_fresh:
            hud = f"Strawberries: {len(active_dets)} | {self.fps_ema:.1f} FPS"
            hud_color = (0, 255, 0) if active_dets else (200, 200, 200)
        else:
            hud = f"Detections: waiting/stale | {self.fps_ema:.1f} FPS"
            hud_color = (0, 165, 255)

        (tw, th), _ = cv2.getTextSize(hud, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
        cv2.rectangle(frame, (8, 25 - th - 4), (18 + tw, 25 + 6), (0, 0, 0), -1)
        cv2.putText(
            frame, hud, (12, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, hud_color, 1, cv2.LINE_AA
        )

        # 7) Convert the annotated BGR frame back to a ROS `sensor_msgs/Image`
        #    (preserving the original camera timestamp and `frame_id` in `header`)
        #    and publish it to `/strawberry/debug_image` for RViz2.
        if self.pub is not None:
            out_msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
            out_msg.header = msg.header
            self.pub.publish(out_msg)


def main():
    """Entry point: initialize ROS 2, spin the viewer node to process incoming
    images/detections, and clean up cleanly when stopped.
    """
    rclpy.init()
    node = StrawberryViewerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
