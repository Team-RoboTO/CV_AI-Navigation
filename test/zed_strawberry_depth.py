#!/usr/bin/env python3
"""
Conversion model.

From pt to onnx
yolo segment export model=yolo26_strawberry_V3.pt \
  format=onnx device=cpu imgsz=1920 batch=1 dynamic=False

from onnx to .engine (mandatory to do this step from the jetson)
/usr/src/tensorrt/bin/trtexec \
  --onnx=yolo26_strawberry_V3.onnx \
  --saveEngine=yolo26_strawberry_V3_fp16.engine \
  --fp16
"""

from pathlib import Path

import cv2
import numpy as np
import pycuda.autoprimaryctx  # Retain the device's primary CUDA context.
import pycuda.driver as cuda
import pyzed.sl as sl
import rclpy
import tensorrt as trt
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

CLASSES = ("half_ripe_strawberry", "ripe_strawberry", "unripe_strawberry",
           "ripe_with_wasp_sticker")
COLORS = ((0, 175, 255), (40, 40, 245), (50, 210, 50), (220, 70, 220))
SIZE = 1920
TOPIC = "/strawberry/annotated"


class Segmenter:
    def __init__(self, path):
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(Path(path).read_bytes())
        if self.engine is None:
            raise RuntimeError("Engine not valid.")
        self.context = self.engine.create_execution_context()
        self.stream = cuda.Stream()
        self.host = {}
        self.device = {}
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            shape = tuple(self.engine.get_tensor_shape(name))
            if min(shape) <= 0:
                raise ValueError(f"Needed static engine. {name}: {shape}")
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            self.host[shape] = cuda.pagelocked_empty(shape, dtype)
            self.device[shape] = cuda.mem_alloc(self.host[shape].nbytes)
            self.context.set_tensor_address(name, int(self.device[shape]))
        self.input = (1, 3, SIZE, SIZE)
        self.det = (1, 40, 75600)
        self.proto = (1, 32, 480, 480)
        if set(self.host) != {self.input, self.det, self.proto}:
            raise ValueError(f"Wrong shapes: {list(self.host)}")

    def annotate(self, frame, threshold, cloud):
        h, w = frame.shape[:2]
        scale = SIZE / max(h, w)
        rw, rh = round(w * scale), round(h * scale)
        x, y = (SIZE - rw) // 2, (SIZE - rh) // 2
        canvas = np.full((SIZE, SIZE, 3), 114, np.uint8)
        canvas[y:y+rh, x:x+rw] = cv2.resize(frame, (rw, rh))
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        np.multiply(rgb.transpose(2, 0, 1), 1 / 255., out=self.host[self.input][0])
        cuda.memcpy_htod_async(self.device[self.input], self.host[self.input], self.stream)
        if not self.context.execute_async_v3(self.stream.handle):
            raise RuntimeError("TensorRT Inference failed")
        for shape in (self.det, self.proto):
            cuda.memcpy_dtoh_async(self.host[shape], self.device[shape], self.stream)
        self.stream.synchronize()

        rows = self.host[self.det][0].T
        rows = rows[rows[:, 4:8].max(axis=1) > threshold].astype(np.float32)
        if not len(rows):
            return frame
        classes = rows[:, 4:8].argmax(axis=1)
        scores = rows[:, 4:8].max(axis=1)
        boxes = rows[:, :4].copy()
        boxes[:, :2] -= boxes[:, 2:] / 2  # centro -> angolo superiore sinistro
        keep = []
        for cls in np.unique(classes):
            ids = np.flatnonzero(classes == cls)
            picked = cv2.dnn.NMSBoxes(boxes[ids].tolist(), scores[ids].tolist(),
                                      threshold, 0.45)
            keep.extend(ids[np.asarray(picked, dtype=int).ravel()])
        prototypes = self.host[self.proto][0].astype(np.float32).reshape(32, -1)
        labels = []
        for i in keep:
            bx, by, bw, bh = boxes[i]
            x1, x2 = np.clip(np.rint((np.array([bx, bx+bw])-x)*w/rw), 0, w).astype(int)
            y1, y2 = np.clip(np.rint((np.array([by, by+bh])-y)*h/rh), 0, h).astype(int)
            if x2 <= x1 or y2 <= y1:
                continue
            logits = (rows[i, 8:] @ prototypes).reshape(self.proto[-2:])
            unpadded = cv2.resize(logits, (SIZE, SIZE))[y:y+rh, x:x+rw]
            mask = cv2.resize(unpadded, (w, h))[y1:y2, x1:x2] > 0
            color = COLORS[classes[i]]
            roi = frame[y1:y2, x1:x2]
            roi[mask] = roi[mask] * 0.55 + np.array(color) * 0.45
            distance = "N/D"
            if cloud is not None and cloud.shape[:2] == (h, w):
                points = cloud[y1:y2, x1:x2, :3][mask]
                valid = points[np.isfinite(points).all(axis=1) & (points[:, 2] > 0)]
                if len(valid) >= max(5, len(points) / 2):
                    meters = np.median(np.linalg.norm(valid, axis=1))
                    distance = f"{meters:.2f} m"
            label = f"{distance}  {CLASSES[classes[i]]} {scores[i]:.2f}"
            labels.append((x1, y1, x2, y2, color, label))
        for x1, y1, x2, y2, color, label in labels:
            cv2.rectangle(frame, (x1, y1), (x2-1, y2-1), color, 2)
            cv2.putText(frame, label, (x1, max(18, y1-4)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, color, 2, cv2.LINE_AA)
        return frame


class StrawberryNode(Node):
    def __init__(self):
        super().__init__("strawberry_segmentation")
        filename = "yolo26_strawberry_V4_fp16.engine"
        local_engine = Path.cwd() / filename
        default_engine = local_engine if local_engine.is_file() else Path("/workspaces/isaac_ros-dev/AI-models") / filename
        engine = self.declare_parameter("engine_path", str(default_engine)).value
        self.threshold = self.declare_parameter("threshold", 0.30).value
        compensation = self.declare_parameter("exposure_compensation", 35).value
        if not 0 <= compensation <= 100:
            raise ValueError("exposure_compensation deve essere compreso tra 0 e 100")
        self.segmenter = Segmenter(engine)
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, TOPIC, 1)
        self.camera = sl.Camera()
        params = sl.InitParameters()
        params.camera_resolution = sl.RESOLUTION.HD1200
        params.camera_fps = 30
        params.depth_mode = sl.DEPTH_MODE.NEURAL
        params.coordinate_units = sl.UNIT.METER
        self.image = sl.Mat()
        self.cloud = sl.Mat()
        self.capture = sl.RuntimeParameters()
        status = self.camera.open(params)
        if status != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED connection failed: {status}")
        for setting, value in (
            (sl.VIDEO_SETTINGS.AEC_AGC, 1),
            (sl.VIDEO_SETTINGS.WHITEBALANCE_AUTO, 1),
            (sl.VIDEO_SETTINGS.EXPOSURE_COMPENSATION, compensation),
        ):
            status = self.camera.set_camera_settings(setting, value)
            if status != sl.ERROR_CODE.SUCCESS:
                self.get_logger().warning(f"ZED: impostazione {setting}={value} fallita: {status}")
        self.create_timer(1 / 30, self.tick)
        self.get_logger().info(f"Image annotated in: {TOPIC}")

    def tick(self):
        if self.camera.grab(self.capture) != sl.ERROR_CODE.SUCCESS:
            return
        stamp = self.get_clock().now().to_msg()
        if self.camera.retrieve_image(self.image, sl.VIEW.LEFT) != sl.ERROR_CODE.SUCCESS:
            return
        frame = cv2.cvtColor(self.image.get_data(), cv2.COLOR_BGRA2BGR)
        cloud = None
        if self.camera.retrieve_measure(self.cloud, sl.MEASURE.XYZRGBA) == sl.ERROR_CODE.SUCCESS:
            cloud = self.cloud.get_data(deep_copy=False)
        annotated = self.segmenter.annotate(frame, self.threshold, cloud)
        msg = self.bridge.cv2_to_imgmsg(annotated, "bgr8")
        msg.header.stamp = stamp
        msg.header.frame_id = "camera_color_optical_frame"
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = StrawberryNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.camera.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
