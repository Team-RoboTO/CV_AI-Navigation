#!/usr/bin/env python3

"""
ZED X Mini + TensorRT YOLO26-seg detector for strawberry detection and segmentation.

High-level overview of what this ROS 2 node does:
  1) Opens the ZED stereo camera using the Stereolabs ZED SDK and grabs frames
     from the left RGB lens.
  2) Resizes and pads ("letterboxes") each camera image on the GPU with a small
     CUDA kernel so it matches the square input expected by the AI model without
     stretching or distorting the strawberries.
  3) Runs the TensorRT engine (yolov26_strawberry_V4.engine) on the Jetson GPU.
     Because this is an instance-segmentation model (YOLO26-seg), the engine
     produces TWO outputs:
       - Output A (detections): bounding boxes, confidence scores, class IDs,
         plus 32 mask weights ("coefficients") per detected strawberry.
       - Output B (prototypes): 32 shared 2D base patterns ("prototype masks")
         covering the image.
  4) Combines each strawberry's 32 weights with the 32 prototype masks to build
     its exact pixel-by-pixel binary mask (0 = background, 255 = strawberry).
  5) Publishes the detections + masks, standard 2D bounding boxes, camera
     calibration (CameraInfo), optional IMU data, and the raw camera image on
     ROS 2 topics so the viewer node (and RViz2) can display everything live.

Classes trained in yolov26_strawberry_V4:
    0 = half_ripe_strawberry
    1 = ripe_strawberry
    2 = unripe_strawberry
    3 = ripe_with_wasp_sticker
"""

import math
import os

# Force underlying C/Fortran math libraries (used internally by NumPy and OpenCV)
# to use a single CPU thread instead of spawning one thread per CPU core.
# Note: these environment variables MUST be set before importing numpy/cv2.
# Why: on the Jetson, the ZED SDK, ROS 2 middleware, and our capture thread are
# already running; extra OpenMP/BLAS threads cause CPU contention and latency spikes.
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")

import threading
from typing import List, Tuple

import cv2
import numpy as np

# Also cap OpenCV's internal thread pool to 1 thread and disable OpenCL so OpenCV
# runs predictable single-threaded CPU ops without fighting our CUDA context.
cv2.setNumThreads(1)
try:
    cv2.ocl.setUseOpenCL(False)
except Exception:
    pass

import pycuda.driver as cuda
import pyzed.sl as sl
import rclpy
import tensorrt as trt
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from pycuda.compiler import SourceModule
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time as RclpyTime
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from strawberry.msg import StrawberryDetection, StrawberryDetectionArray

# -----------------------------------------------------------------------------
# CONFIG & CONSTANTS
# -----------------------------------------------------------------------------
# Default path to the compiled TensorRT .engine file inside the Jetson Docker
# container. TensorRT engines are hardware-specific (tied to the exact Jetson GPU
# and JetPack/TensorRT version), so they live in AI-models/ outside colcon install.
DEFAULT_ENGINE = "/workspaces/isaac_ros-dev/AI-models/yolo26_strawberry_V4_fp16.engine"


def default_engine_path() -> str:
    """Return the engine path from the STRAWBERRY_ENGINE_PATH environment variable
    if the user exported one in the terminal; otherwise fall back to DEFAULT_ENGINE.
    Note: if the ROS parameter `engine_path` is passed via launch/YAML, it overrides this.
    """
    return os.environ.get("STRAWBERRY_ENGINE_PATH", DEFAULT_ENGINE)


ENGINE_PATH = default_engine_path()

# Lookup table mapping human-readable ZED resolution names to (width, height) in
# pixels for a single lens (left eye). We need the exact width and height before
# opening the camera so we can allocate the right amount of GPU memory upfront.
ZED_RESOLUTIONS = {
    "VGA":    (672, 376),
    "SVGA":   (960, 600),
    "HD720":  (1280, 720),
    "HD1080": (1920, 1080),
    "HD1200": (1920, 1200),
}

# Constants baked into the neural network architecture during training:
# - NUM_MASK_COEFFS = 32: every YOLO-seg detection outputs 32 numbers that act as
#   weights to mix the 32 prototype masks into one object's segmentation mask.
# - CLASS_NAMES: maps the integer class ID predicted by the model (0..3) to the
#   exact label string used in the training dataset.
NUM_MASK_COEFFS = 32
CLASS_NAMES = {
    0: "half_ripe_strawberry",
    1: "ripe_strawberry",
    2: "unripe_strawberry",
    3: "ripe_with_wasp_sticker",
}

# Safety caps so CPU post-processing stays fast even if the confidence threshold
# is set very low and hundreds of noisy boxes appear in one frame:
# - MAX_CANDIDATES: max raw candidate boxes kept before Non-Maximum Suppression (NMS).
# - MAX_DETECTIONS: max final strawberries published per frame.
MAX_CANDIDATES = 100
MAX_DETECTIONS = 30

# Default values for all ROS 2 parameters (can be overridden in config/zed_strawberry.yaml
# or from the command line / launch file without editing this Python file).
DEFAULT_RESOLUTION = "SVGA"
DEFAULT_FPS = 60
DEFAULT_IMAGE_FLIP = False
DEFAULT_AUTO_EXPOSURE = True
DEFAULT_EXPOSURE = 60
DEFAULT_GAIN = 50
DEFAULT_AUTO_WHITE_BALANCE = True
DEFAULT_THRESHOLD = 0.25
DEFAULT_NMS_IOU = 0.45
DEFAULT_MASK_THRESHOLD = 0.50
DEFAULT_PUBLISH_IMAGE_EVERY = 1
DEFAULT_PUBLISH_IMU = False
DEFAULT_CAMERA_INFO_EVERY = 60
DEFAULT_FRAME_ID = "camera_color_optical_frame"
DEFAULT_IMU_FRAME_ID = "zed_imu_link"
DEFAULT_IMAGE_TOPIC = "/strawberry/image_raw"
DEFAULT_DETECTIONS_TOPIC = "/detector/strawberries"
DEFAULT_BBOX_TOPIC = "/detector/strawberries_bbox"


class ZedStrawberryDetectorNode(Node):
    """ROS 2 node that captures ZED images, runs YOLO26-seg in TensorRT, and publishes
    strawberry bounding boxes + pixel segmentation masks.
    """

    def __init__(self):
        # Initialize the ROS 2 Node with its default node name "zed_strawberry_detector".
        super().__init__("zed_strawberry_detector")

        # ── Step 0: Declare and read ROS 2 parameters ────────────────────────
        # In ROS 2, every configurable setting must first be registered with
        # `declare_parameter(name, default_value)` before reading it with
        # `get_parameter(name).value`. If a YAML file or launch file passes a
        # custom value for any of these names, ROS automatically substitutes it.

        # Inference / post-processing parameters:
        self.declare_parameter("engine_path", ENGINE_PATH)
        self.declare_parameter("threshold", DEFAULT_THRESHOLD)
        self.declare_parameter("nms_iou", DEFAULT_NMS_IOU)
        self.declare_parameter("mask_threshold", DEFAULT_MASK_THRESHOLD)
        self.declare_parameter("publish_image_every", DEFAULT_PUBLISH_IMAGE_EVERY)
        self.declare_parameter("publish_imu", DEFAULT_PUBLISH_IMU)
        self.declare_parameter("enable_ros_logs", True)

        # Camera hardware & ROS topic parameters:
        self.declare_parameter("resolution", DEFAULT_RESOLUTION)
        self.declare_parameter("fps", DEFAULT_FPS)
        self.declare_parameter("image_flip", DEFAULT_IMAGE_FLIP)
        self.declare_parameter("auto_exposure", DEFAULT_AUTO_EXPOSURE)
        self.declare_parameter("exposure", DEFAULT_EXPOSURE)
        self.declare_parameter("gain", DEFAULT_GAIN)
        self.declare_parameter("auto_white_balance", DEFAULT_AUTO_WHITE_BALANCE)
        self.declare_parameter("camera_info_every", DEFAULT_CAMERA_INFO_EVERY)
        self.declare_parameter("frame_id", DEFAULT_FRAME_ID)
        self.declare_parameter("imu_frame_id", DEFAULT_IMU_FRAME_ID)
        self.declare_parameter("image_topic", DEFAULT_IMAGE_TOPIC)
        self.declare_parameter("detections_topic", DEFAULT_DETECTIONS_TOPIC)
        self.declare_parameter("bbox_topic", DEFAULT_BBOX_TOPIC)

        # Read parameter values and cast them explicitly to Python types (str, float,
        # int, bool) so accidental YAML formatting (e.g. `threshold: 0` as int) never
        # causes subtle type bugs later in the math.
        self.engine_path = str(self.get_parameter("engine_path").value)
        self.threshold = float(self.get_parameter("threshold").value)
        self.nms_iou = float(self.get_parameter("nms_iou").value)
        self.mask_threshold = float(self.get_parameter("mask_threshold").value)
        self.publish_image_every = int(self.get_parameter("publish_image_every").value)
        self.publish_imu = bool(self.get_parameter("publish_imu").value)
        self.enable_ros_logs = bool(self.get_parameter("enable_ros_logs").value)

        # Convert resolution string (e.g. "svga" -> "SVGA") and look up pixel dimensions.
        res_name = str(self.get_parameter("resolution").value).upper()
        if res_name not in ZED_RESOLUTIONS:
            raise RuntimeError(
                f"Unknown ZED resolution '{res_name}'. Supported: {sorted(ZED_RESOLUTIONS)}"
            )
        self.resolution_name = res_name
        self.native_w, self.native_h = ZED_RESOLUTIONS[res_name]
        self.fps = int(self.get_parameter("fps").value)
        self.image_flip = bool(self.get_parameter("image_flip").value)
        self.auto_exposure = bool(self.get_parameter("auto_exposure").value)
        self.exposure = int(self.get_parameter("exposure").value)
        self.gain = int(self.get_parameter("gain").value)
        self.auto_white_balance = bool(self.get_parameter("auto_white_balance").value)
        self.camera_info_every = int(self.get_parameter("camera_info_every").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.imu_frame_id = str(self.get_parameter("imu_frame_id").value)
        self.image_topic = str(self.get_parameter("image_topic").value)
        self.detections_topic = str(self.get_parameter("detections_topic").value)
        self.bbox_topic = str(self.get_parameter("bbox_topic").value)

        # ── 1. CUDA & TensorRT Initialization ────────────────────────────────
        # Initialize the NVIDIA CUDA driver API and create a GPU execution context
        # on GPU 0 (the Jetson's integrated GPU).
        # Important threading rule in CUDA: a CUDA context belongs to whichever OS
        # thread currently has it "pushed" on its stack. Right now `__init__` is
        # running on the main thread, so `make_context()` pushes it onto the main
        # thread. At the end of Section 3 we call `self.cuda_ctx.pop()` to detach
        # it from the main thread, so our background `loop()` thread can `push()`
        # and `pop()` it safely on every frame.
        cuda.init()
        self.cuda_ctx = cuda.Device(0).make_context()

        # Create TensorRT's logger (WARNING shows warnings/errors; INTERNAL_ERROR
        # silences warnings when ROS logs are disabled) and load standard TensorRT
        # plugins (such as EfficientNMS_TRT, which is needed when nms=True).
        self.logger_trt = trt.Logger(
            trt.Logger.WARNING if self.enable_ros_logs else trt.Logger.INTERNAL_ERROR
        )
        trt.init_libnvinfer_plugins(self.logger_trt, "")

        # Verify the .engine file actually exists on disk before trying to read it.
        if not os.path.isfile(self.engine_path):
            raise RuntimeError(f"TensorRT engine file not found: {self.engine_path}")

        # Read the binary .engine file from disk and deserialize it into a GPU
        # `ICudaEngine` object, then create an `IExecutionContext` (`self.trt_ctx`)
        # which holds the state needed to actually run inference calls.
        with open(self.engine_path, "rb") as f:
            self.engine = trt.Runtime(self.logger_trt).deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f"Could not deserialize TensorRT engine: {self.engine_path}")

        self.trt_ctx = self.engine.create_execution_context()

        # Loop over all input/output tensors inside the TensorRT engine to discover
        # their names and shapes automatically.
        # Why we don't just write `get_tensor_name(0)`, `(1)`, `(2)`:
        # YOLO-seg has 1 input ("images") and 2 outputs ("output0" detections and
        # "output1" mask prototypes). Depending on the exporter/TensorRT version,
        # the two outputs can appear in either order. Checking `TensorIOMode` (INPUT
        # vs OUTPUT) and tensor rank (3D vs 4D) makes this immune to ordering changes.
        self.in_name = None
        in_shape = None
        output_tensors: List[Tuple[str, Tuple[int, ...]]] = []

        for idx in range(self.engine.num_io_tensors):
            t_name = self.engine.get_tensor_name(idx)
            t_shape = tuple(int(x) for x in self.engine.get_tensor_shape(t_name))
            # Negative dimensions (usually -1) indicate dynamic shapes. Our pre-allocated
            # GPU buffers require fixed static dimensions (exported with dynamic=False).
            if any(x <= 0 for x in t_shape):
                raise RuntimeError(
                    f"Dynamic tensor shape {t_name}={t_shape}. Export with dynamic=False."
                )
            t_mode = self.engine.get_tensor_mode(t_name)
            if t_mode == trt.TensorIOMode.INPUT:
                self.in_name = t_name
                in_shape = t_shape
            else:
                output_tensors.append((t_name, t_shape))

        if self.in_name is None or in_shape is None:
            raise RuntimeError("No input tensor found in TensorRT engine.")
        if len(output_tensors) != 2:
            raise RuntimeError(
                f"Expected 2 output tensors (detections + mask protos) for YOLO-seg, "
                f"found {len(output_tensors)}: {output_tensors}"
            )

        # Extract network input height, width, and channels (e.g. [1, 3, 960, 960] ->
        # net_h=960, net_w=960, input_channels=3).
        # `channel_stride` = number of pixels in a single color plane (H * W).
        # Because YOLO expects NCHW planar memory ([all R pixels, all G pixels, all B pixels]),
        # pixel (x, y) has R at `o`, G at `o + channel_stride`, B at `o + 2*channel_stride`.
        self.net_h, self.net_w, self.input_channels = self._parse_input_shape(in_shape)
        self.channel_stride = self.net_h * self.net_w

        # Identify which output tensor is detections (3D) vs prototype masks (4D).
        self.det_name, self.det_shape, self.proto_name, self.proto_shape = (
            self._classify_seg_outputs(output_tensors)
        )

        # Prototype tensor shape is [1, 32, proto_h, proto_w] (typically 1/4 of input
        # resolution, e.g. 240x240 when input is 960x960, or 160x160 when input is 640x640).
        # `proto_scale_x` and `proto_scale_y` convert coordinates from network input
        # pixels (e.g. 0..960) down to prototype mask pixels (e.g. 0..240).
        self.proto_h = int(self.proto_shape[2])
        self.proto_w = int(self.proto_shape[3])
        self.proto_scale_x = float(self.proto_w) / float(self.net_w)
        self.proto_scale_y = float(self.proto_h) / float(self.net_h)

        # Compute "letterbox" resize + padding parameters:
        # The ZED image is wide (e.g. 960x600, aspect ratio 16:10), while the YOLO
        # engine usually expects a square image (e.g. 960x960 or 640x640, ratio 1:1).
        # If we simply stretched 960x600 -> 960x960, every strawberry would look
        # vertically squashed/stretched and accuracy would drop.
        # Instead, we pick one uniform `scale` factor that fits the whole image inside
        # (net_w, net_h), and center it with equal gray borders (`pad_x_net`, `pad_y_net`):
        #   - Example 960x600 -> 960x960: scale = 1.0, active image = 960x600,
        #     pad_x_net = 0, pad_y_net = (960 - 600) // 2 = 180 px top and 180 px bottom.
        #   - Example 960x600 -> 640x640: scale = 640/960 = 0.6667 (scale_net_to_native = 1.5),
        #     active image = 640x400, pad_x_net = 0, pad_y_net = (640 - 400) // 2 = 120 px.
        scale = min(
            float(self.net_w) / float(self.native_w),
            float(self.net_h) / float(self.native_h),
        )
        self.scale_net_to_native = 1.0 / scale
        self.unscaled_w_net = int(round(float(self.native_w) * scale))
        self.unscaled_h_net = int(round(float(self.native_h) * scale))
        self.pad_x_net = int((self.net_w - self.unscaled_w_net) // 2)
        self.pad_y_net = int((self.net_h - self.unscaled_h_net) // 2)

        # Inspect the detection tensor shape to check whether NMS is already baked into
        # the TensorRT engine ("post_nms") or whether we need to run NMS on CPU ("raw").
        (
            self.output_mode,
            self.output_channels,
            self.num_anchors,
            self.channels_first,
        ) = self._parse_det_output_shape(self.det_shape)

        if self.output_mode == "post_nms":
            # In post-NMS format ([1, 300, 38]), each row already holds the winning
            # `class_id` as a single float, so the number of classes comes from CLASS_NAMES.
            self.num_classes = len(CLASS_NAMES)
        else:
            # In raw format ([1, C, A]), C = 4 box coords + num_classes + 32 mask coeffs.
            self.num_classes = self.output_channels - 4 - NUM_MASK_COEFFS
            if self.num_classes <= 0:
                raise RuntimeError(
                    f"Invalid raw seg output channels C={self.output_channels} "
                    f"for shape {self.det_shape}."
                )

        if self.enable_ros_logs:
            self.get_logger().info(
                f"Loaded engine: {self.engine_path} | input={in_shape}, "
                f"det={self.det_name}{self.det_shape} ({self.output_mode}), "
                f"proto={self.proto_name}{self.proto_shape}, "
                f"ZED={self.native_w}x{self.native_h}@{self.fps}fps"
            )

        # ── 2. Pre-allocate CPU & GPU Memory Buffers ─────────────────────────
        # Check the exact NumPy data type expected by each TensorRT binding (normally
        # float32 = 4 bytes per number, even when internal engine layers use FP16).
        in_dtype = trt.nptype(self.engine.get_tensor_dtype(self.in_name))
        if in_dtype != np.float32:
            raise RuntimeError(
                f"Engine input dtype is {in_dtype}, expected float32."
            )
        det_dtype = trt.nptype(self.engine.get_tensor_dtype(self.det_name))
        proto_dtype = trt.nptype(self.engine.get_tensor_dtype(self.proto_name))

        # Allocate "page-locked" (pinned) CPU RAM buffers (`h_` prefix = Host/CPU):
        # Normal Python/NumPy memory can be moved or paged out by the Linux kernel,
        # which prevents the GPU's DMA controller from writing directly to it.
        # `pagelocked_empty` locks these arrays at fixed physical RAM addresses so
        # `memcpy_dtoh_async` can transfer results from GPU -> CPU at maximum speed.
        # `np.prod(shape)` computes the total number of elements in the tensor.
        self.h_det = cuda.pagelocked_empty(int(np.prod(self.det_shape)), dtype=det_dtype)
        self.h_proto = cuda.pagelocked_empty(int(np.prod(self.proto_shape)), dtype=proto_dtype)

        # Allocate GPU VRAM buffers (`d_` prefix = Device/GPU):
        # - d_in   : float32 RGB network input (channels * net_h * net_w * 4 bytes/float32)
        # - d_det  : GPU buffer where TensorRT writes output 0 (detections + mask coeffs)
        # - d_proto: GPU buffer where TensorRT writes output 1 (32 prototype masks)
        # - d_rgba : raw ZED camera image on GPU (native_w * native_h * 4 bytes/pixel BGRA)
        self.d_in = cuda.mem_alloc(self.input_channels * self.net_h * self.net_w * 4)
        self.d_det = cuda.mem_alloc(self.h_det.nbytes)
        self.d_proto = cuda.mem_alloc(self.h_proto.nbytes)
        self.d_rgba = cuda.mem_alloc(self.native_w * self.native_h * 4)

        # Create a CUDA Stream: think of a stream as a FIFO command queue on the GPU.
        # We push 5 async commands into `self.stream` (upload image -> run preprocess
        # kernel -> run TensorRT -> download det -> download proto) and only block
        # the CPU once at the end with `self.stream.synchronize()`.
        self.stream = cuda.Stream()

        # Pre-allocate reusable CPU scratch buffers for decoded boxes and mask weights
        # so we don't allocate new NumPy arrays on every single camera frame.
        self.boxes_buf = np.empty((MAX_CANDIDATES, 4), dtype=np.float32)
        self.coeffs_buf = np.empty((MAX_CANDIDATES, NUM_MASK_COEFFS), dtype=np.float32)

        # ── 3. Compile CUDA Preprocessing Kernel ─────────────────────────────
        # `SourceModule` compiles this small C++/CUDA function at startup using nvcc.
        # When launched on the GPU, thousands of GPU threads execute `pre(...)` in
        # parallel — one thread for each pixel (x, y) of the square network input:
        #   - `x` and `y` are computed from the thread's block index and thread index.
        #   - `o = y * out_w + x` is the flat 1D pixel offset in the output plane.
        #   - If (x, y) falls outside the active resized camera area (i.e. inside the
        #     top/bottom/left/right letterbox border), write gray `0.447f` (114 / 255,
        #     the standard YOLO padding color) into R, G, and B.
        #   - Otherwise, map (x, y) back to the corresponding source pixel (sx, sy) in
        #     the native ZED image using nearest-neighbor scaling.
        #   - The ZED image stores 4 bytes per pixel in BGRA order:
        #       in[i + 0] = Blue, in[i + 1] = Green, in[i + 2] = Red, in[i + 3] = Alpha.
        #     We divide R, G, B by 255.0f to normalize [0..255] -> [0.0..1.0], ignore
        #     Alpha, and write them into the 3 separate NCHW color planes.
        mod = SourceModule(f"""
        __global__ void pre(const unsigned char* in, float* out,
                            int in_w, int in_h, int out_w, int out_h) {{
            int x = blockIdx.x * blockDim.x + threadIdx.x;
            int y = blockIdx.y * blockDim.y + threadIdx.y;
            if (x < out_w && y < out_h) {{
                int pad_x      = {self.pad_x_net};
                int pad_y      = {self.pad_y_net};
                int unscaled_w = {self.unscaled_w_net};
                int unscaled_h = {self.unscaled_h_net};
                int o = y * out_w + x;
                if (x < pad_x || x >= (pad_x + unscaled_w) ||
                    y < pad_y || y >= (pad_y + unscaled_h)) {{
                    out[o]                              = 0.447f;
                    out[o + {self.channel_stride}]      = 0.447f;
                    out[o + {2 * self.channel_stride}]  = 0.447f;
                }} else {{
                    int sx = (int)((x - pad_x) * {self.scale_net_to_native:.8f}f);
                    int sy = (int)((y - pad_y) * {self.scale_net_to_native:.8f}f);
                    if (sx >= in_w) sx = in_w - 1;
                    if (sy >= in_h) sy = in_h - 1;
                    int i = (sy * in_w + sx) * 4;
                    out[o]                              = (float)in[i+2] / 255.0f;  // R
                    out[o + {self.channel_stride}]      = (float)in[i+1] / 255.0f;  // G
                    out[o + {2 * self.channel_stride}]  = (float)in[i]   / 255.0f;  // B
                }}
            }}
        }}
        """)
        self.pre_fn = mod.get_function("pre")
        # Detach the CUDA context from the main thread now that initialization is done,
        # so the background `self.loop` thread can acquire (`push`) it cleanly.
        self.cuda_ctx.pop()

        # ── 4. Create ROS 2 Publishers ───────────────────────────────────────
        # Quality of Service (QoS) controls how ROS 2 delivers messages over DDS:
        # - For live camera frames and detections (`qos`), we use `BEST_EFFORT` with
        #   `KEEP_LAST` depth=1: if a subscriber (like RViz2 over Wi-Fi or under load)
        #   is slower than 60 FPS, old frames are dropped immediately instead of
        #   queuing up and causing multi-second visual lag.
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # - For `/camera_info` (`cam_info_qos`), intrinsics never change, so we publish
        #   them only once every 60 frames. Using `RELIABLE` + `TRANSIENT_LOCAL` makes
        #   ROS "latch" (save) the last message and deliver it immediately to any node
        #   that starts up later.
        cam_info_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Full strawberry detections + cropped binary segmentation masks (used by viewer):
        self.seg_pub = self.create_publisher(
            StrawberryDetectionArray, self.detections_topic, qos
        )
        # Standard ROS 2 2D bounding boxes (useful for generic ROS tools / navigation):
        self.bbox_pub = self.create_publisher(Detection2DArray, self.bbox_topic, qos)
        # Optional ZED IMU topic (created only if `publish_imu` is True):
        if self.publish_imu:
            self.zed_pub = self.create_publisher(Imu, "/zed/imu_data", qos)
        # Raw ZED left camera image topic (consumed by strawberry_viewer_node.py):
        if self.publish_image_every > 0:
            self.img_pub = self.create_publisher(Image, self.image_topic, 1)
        self.cam_info_pub = self.create_publisher(CameraInfo, "/camera_info", cam_info_qos)

        # TF broadcasters to visualize both the camera frame and detected strawberries in RViz2:
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        cam_tf = TransformStamped()
        cam_tf.header.stamp = self.get_clock().now().to_msg()
        cam_tf.header.frame_id = "world"
        cam_tf.child_frame_id = self.frame_id
        cam_tf.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(cam_tf)

        # CvBridge converts between OpenCV/NumPy image arrays and ROS `sensor_msgs/Image`.
        self.bridge = CvBridge()
        self.frame_count = 0

        # ── 5. Open and Configure the ZED Camera ─────────────────────────────
        self.zed = sl.Camera()
        params = sl.InitParameters()
        # Look up the ZED SDK enum (e.g. `sl.RESOLUTION.SVGA` or `sl.RESOLUTION.HD1200`).
        params.camera_resolution = getattr(sl.RESOLUTION, self.resolution_name)
        params.camera_fps = self.fps
        # Disable ZED stereo depth computation (`DEPTH_MODE.NONE`): YOLO segmentation
        # only needs the 2D RGB left image, and turning depth off saves lots of GPU time.
        params.depth_mode = sl.DEPTH_MODE.NEURAL
        params.coordinate_system = sl.COORDINATE_SYSTEM.IMAGE 
        params.coordinate_units = sl.UNIT.METER
        # Flip image 180 degrees in hardware/SDK if the camera is mounted upside-down.
        params.camera_image_flip = sl.FLIP_MODE.ON if self.image_flip else sl.FLIP_MODE.OFF

        err = self.zed.open(params)
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"Could not open ZED camera: {err}")

        # Configure camera exposure, gain, and white balance:
        # When `auto_exposure` is True (default for lab testing), ZED's automatic
        # AEC/AGC adjusts brightness automatically. When False, fixed `exposure` and
        # `gain` values from YAML are locked in.
        self.zed.set_camera_settings(sl.VIDEO_SETTINGS.AEC_AGC, 1 if self.auto_exposure else 0)
        if not self.auto_exposure:
            self.zed.set_camera_settings(sl.VIDEO_SETTINGS.EXPOSURE, self.exposure)
            self.zed.set_camera_settings(sl.VIDEO_SETTINGS.GAIN, self.gain)
        self.zed.set_camera_settings(
            sl.VIDEO_SETTINGS.WHITEBALANCE_AUTO, 1 if self.auto_white_balance else 0
        )

        # Read the left camera's factory optical calibration (focal lengths fx, fy
        # and optical center cx, cy in pixels) once at startup, and pre-fill the
        # `CameraInfo` message so we don't query the ZED SDK on every frame.
        calib = (
            self.zed.get_camera_information()
            .camera_configuration
            .calibration_parameters
            .left_cam
        )
        self.cam_info_msg = CameraInfo()
        self.cam_info_msg.header.frame_id = self.frame_id
        self.cam_info_msg.width = self.native_w
        self.cam_info_msg.height = self.native_h
        # 3x3 intrinsic camera matrix K flattened row-major:
        self.cam_info_msg.k = [
            calib.fx, 0.0, calib.cx,
            0.0, calib.fy, calib.cy,
            0.0, 0.0, 1.0,
        ]
        # ZED rectified left images are already undistorted by the SDK, so distortion D = 0.
        self.cam_info_msg.d = [0.0, 0.0, 0.0, 0.0]
        self.cam_info_msg.distortion_model = "plumb_bob"

        self.initial_orientation = None
        # Reusable ZED SDK image container (`sl.Mat`) that holds the grabbed CPU frame.
        self.mat_cpu = sl.Mat()  
        self.depth_mat=sl.Mat()
        self.runtime=sl.RuntimeParameters()
        self.runtime.confidence_threshold=50 
        self.running = True

        # Start `self.loop` in a background daemon thread (`daemon=True` ensures the
        # thread exits automatically if the Python process terminates). Meanwhile,
        # `rclpy.spin(node)` in `main()` keeps the ROS 2 node alive on the main thread.
        threading.Thread(target=self.loop, daemon=True).start()

    # ------------------------------------------------------------------
    # TensorRT shape & coordinate helper methods
    # ------------------------------------------------------------------
    def _parse_input_shape(self, in_shape: Tuple[int, ...]) -> Tuple[int, int, int]:
        """Extract `(net_h, net_w, channels)` from the 4D TensorRT input shape.

        Standard Ultralytics exports use NCHW order:
            `[batch_size, channels, height, width]`, e.g. `(1, 3, 960, 960)`.
        """
        dims = [int(d) for d in in_shape]
        if len(dims) != 4 or any(d <= 0 for d in dims):
            raise RuntimeError(f"Unsupported input shape {in_shape}. Export with dynamic=False.")
        # Check axis 1 is channels (3 for RGB, 1 for grayscale).
        if dims[1] in (1, 3):
            return int(dims[2]), int(dims[3]), int(dims[1])
        raise RuntimeError(
            f"Unsupported input layout {in_shape}. Expected NCHW [1, 3, H, W]."
        )

    def _classify_seg_outputs(
        self, outputs: List[Tuple[str, Tuple[int, ...]]]
    ) -> Tuple[str, Tuple[int, ...], str, Tuple[int, ...]]:
        """Figure out which of the two TensorRT output tensors is the detections
        table and which one is the prototype masks grid.

        - The prototype masks tensor is 4D with 32 channels on axis 1:
          `[1, 32, proto_h, proto_w]` (for example `[1, 32, 240, 240]`).
        - The detections tensor is 3D:
          `[1, 300, 38]` (with NMS) or `[1, 40, num_anchors]` (without NMS).

        Returns `(det_name, det_shape, proto_name, proto_shape)`.
        """
        det_entry = None
        proto_entry = None
        for name, shape in outputs:
            if len(shape) == 4 and shape[1] == NUM_MASK_COEFFS:
                proto_entry = (name, shape)
            elif len(shape) == 3:
                det_entry = (name, shape)

        if det_entry is None or proto_entry is None:
            raise RuntimeError(
                f"Could not match YOLO-seg outputs (3D det + 4D [1,{NUM_MASK_COEFFS},H,W] proto) "
                f"from {outputs}"
            )
        return det_entry[0], det_entry[1], proto_entry[0], proto_entry[1]

    def _parse_det_output_shape(
        self, det_shape: Tuple[int, ...]
    ) -> Tuple[str, int, int, bool]:
        """Inspect the 3D detections tensor shape and determine its format.

        Returns `(mode, num_channels, num_rows_or_anchors, channels_first)`:
          - `mode == "post_nms"`: exported with `nms=True` (recommended).
            Each row has `6 + 32 = 38` values: `[x1, y1, x2, y2, conf, class_id, mc0..mc31]`,
            and there are at most `max_det` (typically 300) rows -> shape `[1, 300, 38]`.
          - `mode == "raw"`: exported with `nms=False`.
            One axis has `4 + num_classes + 32` channels (40 for our 4 strawberry classes),
            and the other axis has thousands of raw anchor predictions (e.g. 8400 or 18900).
          - `channels_first`: True if shape is `[1, C, N]` (needs `.T` transpose so each
            row is one detection), False if shape is already `[1, N, C]`.
        """
        # Drop batch size `1` so we just compare the 2 remaining matrix dimensions (a, b).
        dims = [d for d in det_shape if d != 1]
        if len(dims) != 2:
            raise RuntimeError(f"Unsupported detection output shape: {det_shape}")

        a, b = dims
        post_nms_c = 6 + NUM_MASK_COEFFS  # 6 detection fields + 32 mask weights = 38

        if b == post_nms_c:
            return "post_nms", b, a, False
        if a == post_nms_c:
            return "post_nms", a, b, True

        # In raw mode, the channel dimension C is small (<= 256, here 40), whereas
        # the anchor count is huge (thousands of grid cells across 3 feature scales).
        if a <= 256 and b > a:
            return "raw", a, b, True
        if b <= 256 and a > b:
            return "raw", b, a, False

        raise RuntimeError(f"Could not infer seg detection layout from shape: {det_shape}")

    def _det_output_as_rows(self) -> np.ndarray:
        """Convert the flat 1D pinned output buffer `self.h_det` into a 2D float32
        NumPy table of shape `[num_detections_or_anchors, num_channels]`, where each
        row represents one predicted object.
        """
        det_f32 = np.asarray(self.h_det, dtype=np.float32)
        if self.channels_first:
            # Reshape `[C, A]` and transpose `.T` -> `[A, C]`.
            return det_f32.reshape(self.output_channels, self.num_anchors).T
        return det_f32.reshape(self.num_anchors, self.output_channels)

    def _proto_output_as_chw(self) -> np.ndarray:
        """Convert the flat 1D pinned output buffer `self.h_proto` into a 3D float32
        NumPy array of shape `[32, proto_h, proto_w]` (32 prototype 2D images).
        """
        proto_f32 = np.asarray(self.h_proto, dtype=np.float32)
        return proto_f32.reshape(NUM_MASK_COEFFS, self.proto_h, self.proto_w)

    def _net_x_to_native(self, x_net: np.ndarray) -> np.ndarray:
        """Convert X coordinate(s) from letterboxed network pixels back to native
        ZED image pixels by subtracting horizontal padding and multiplying by scale.
        """
        return (x_net - self.pad_x_net) * self.scale_net_to_native

    def _net_y_to_native(self, y_net: np.ndarray) -> np.ndarray:
        """Convert Y coordinate(s) from letterboxed network pixels back to native
        ZED image pixels by subtracting top padding (`pad_y_net`) and multiplying by scale.
        """
        return (y_net - self.pad_y_net) * self.scale_net_to_native

    # ------------------------------------------------------------------
    # Detection & segmentation mask decoding methods
    # ------------------------------------------------------------------
    def _decode_raw_seg_candidates(self, output: np.ndarray, valid_idx: np.ndarray):
        """Decode candidate detections when the engine is in `"raw"` (pre-NMS) mode.

        Each row in `output` has layout:
          - cols `0..3` : `[center_x, center_y, width, height]` in network pixels
          - cols `4..4+nc` : per-class confidence scores (for classes `0..3`)
          - cols `4+nc..`  : 32 mask coefficients (`mc0..mc31`)

        Steps performed:
          1) Slice only the rows (`valid_idx`) whose confidence beat `self.threshold`.
          2) Find the highest class score (`v_confs`) and winning class ID (`v_classes`)
             for each row using `np.max` and `np.argmax` across axis 1.
          3) Convert `[cx, cy, w, h]` from network pixels into `[Left, Top, Width, Height]`
             in native ZED pixels (`Left = cx - w/2`, `Top = cy - h/2`), because OpenCV's
             `cv2.dnn.NMSBoxes` expects `[Left, Top, Width, Height]`.
          4) Copy the 32 mask coefficients into `self.coeffs_buf`.
        """
        v_data = output[valid_idx]
        class_scores = v_data[:, 4:4 + self.num_classes]
        v_confs = np.max(class_scores, axis=1).astype(np.float32)
        v_classes = np.argmax(class_scores, axis=1).astype(np.int32)

        n = len(v_data)
        boxes = self.boxes_buf[:n]
        boxes[:, 2] = v_data[:, 2] * self.scale_net_to_native
        boxes[:, 3] = v_data[:, 3] * self.scale_net_to_native
        boxes[:, 0] = self._net_x_to_native(v_data[:, 0]) - boxes[:, 2] * 0.5
        boxes[:, 1] = self._net_y_to_native(v_data[:, 1]) - boxes[:, 3] * 0.5

        mc_start = 4 + self.num_classes
        coeffs = self.coeffs_buf[:n]
        coeffs[:] = v_data[:, mc_start:mc_start + NUM_MASK_COEFFS]
        return boxes, coeffs, v_confs, v_classes

    def _decode_post_nms_rows(self, output: np.ndarray):
        """Decode detections when the engine is in `"post_nms"` mode (`nms=True`).

        Each row in `output` (up to 300 rows) has 38 columns:
          - cols `0..3` : `[x1, y1, x2, y2]` corners of the bounding box
          - col  `4`    : confidence score (`0.0 .. 1.0`; unused padded rows have `0.0`)
          - col  `5`    : winning class ID (`0, 1, 2, or 3` stored as float)
          - cols `6..37`: 32 mask coefficients (`mc0 .. mc31`)

        Steps performed:
          1) Find all rows where `conf` is a valid finite number and `> self.threshold`.
             If none pass, return `(None, None, None, None)` immediately.
          2) If more than `MAX_DETECTIONS` rows pass, use `np.argpartition` (a fast
             O(N) top-K selector) to keep only the `MAX_DETECTIONS` highest-scoring ones.
          3) Check if corner coordinates are normalized `[0.0 .. 1.0]` (max value <= 2.0)
             or already in network pixels `[0 .. net_w]`; if normalized, multiply by
             `(net_w, net_h)` first.
          4) Convert corners `(x1, y1, x2, y2)` from letterboxed network space back to
             native ZED image pixels, and store them as `[Left, Top, Width, Height]`.
          5) Extract the 32 mask coefficients, confidence scores, and integer class IDs.
        """
        confs = output[:, 4]
        valid_idx = np.nonzero(np.isfinite(confs) & (confs > self.threshold))[0]
        if len(valid_idx) == 0:
            return None, None, None, None

        if len(valid_idx) > MAX_DETECTIONS:
            top_local = np.argpartition(confs[valid_idx], -MAX_DETECTIONS)[-MAX_DETECTIONS:]
            valid_idx = valid_idx[top_local]

        v_data = output[valid_idx]
        n = len(v_data)
        boxes = self.boxes_buf[:n]

        x1 = v_data[:, 0]
        y1 = v_data[:, 1]
        x2 = v_data[:, 2]
        y2 = v_data[:, 3]

        # Auto-detect normalized [0..1] vs pixel-space coordinates:
        coord_abs = np.abs(v_data[:, :4])
        coord_finite = coord_abs[np.isfinite(coord_abs)]
        if coord_finite.size and np.max(coord_finite) <= 2.0:
            x1 = x1 * self.net_w
            x2 = x2 * self.net_w
            y1 = y1 * self.net_h
            y2 = y2 * self.net_h

        # Un-letterbox from network space -> native ZED image space:
        x1n = self._net_x_to_native(x1)
        x2n = self._net_x_to_native(x2)
        y1n = self._net_y_to_native(y1)
        y2n = self._net_y_to_native(y2)

        # Store as [Left, Top, Width, Height] using min/abs so x1<=x2 is guaranteed:
        boxes[:, 0] = np.minimum(x1n, x2n)
        boxes[:, 1] = np.minimum(y1n, y2n)
        boxes[:, 2] = np.abs(x2n - x1n)
        boxes[:, 3] = np.abs(y2n - y1n)

        coeffs = self.coeffs_buf[:n]
        coeffs[:] = v_data[:, 6:6 + NUM_MASK_COEFFS]

        v_confs = v_data[:, 4].astype(np.float32)
        v_classes = v_data[:, 5].astype(np.int32)
        return boxes, coeffs, v_confs, v_classes

    def _decode_instance_mask(
        self,
        mc: np.ndarray,
        proto: np.ndarray,
        L_i: int,
        T_i: int,
        R_i: int,
        B_i: int,
    ) -> np.ndarray:
        """Build the 2D binary segmentation mask for a single detected strawberry.

        Arguments:
          - `mc`   : 1D array of 32 mask weights for this strawberry (`shape = (32,)`).
          - `proto`: 3D array of 32 shared prototype masks (`shape = (32, proto_h, proto_w)`).
          - `L_i, T_i, R_i, B_i`: integer Left, Top, Right, Bottom bounding box corners
            already clamped inside the native ZED image (`0..native_w`, `0..native_h`).

        Step-by-step math:
          1) Compute ROI width `roi_w` and height `roi_h` in native pixels.
          2) Convert the native box corners `(L_i, T_i, R_i, B_i)` back into network
             coordinates `(nx1, ny1, nx2, ny2)` (inverse of `_net_x_to_native`), and
             then multiply by `proto_scale_x/y` to get the slice indices `[py1:py2, px1:px2]`
             inside the low-resolution `proto` grid.
             Why crop `proto` BEFORE multiplying? Because a single strawberry usually
             covers < 2% of the whole frame; multiplying only inside `[py1:py2, px1:px2]`
             does ~50-100x less work on the CPU than computing a full-frame mask.
          3) Compute the weighted sum of the 32 prototype patches using `np.tensordot`:
             `logits[y, x] = sum_{k=0..31} (mc[k] * proto[k, y, x])`.
             Positive logits mean "likely strawberry", negative logits mean "background".
          4) Pass `logits` through the sigmoid activation `1 / (1 + exp(-x))` (clamping
             `logits` to `[-20, 20]` first so `np.exp` never overflows) to convert raw
             scores into probabilities between `0.0` and `1.0`.
          5) Smoothly upsample (`cv2.INTER_LINEAR`) the small probability patch up to
             the exact native bounding-box pixel dimensions `(roi_w, roi_h)`.
          6) Threshold at `self.mask_threshold` (default `0.50`): pixels `>= 0.50`
             become `255` (white = strawberry) and pixels `< 0.50` become `0` (black).
        """
        roi_w = R_i - L_i
        roi_h = B_i - T_i
        if roi_w <= 0 or roi_h <= 0:
            return np.zeros((1, 1), dtype=np.uint8)

        # 1) Native ZED image pixels -> letterboxed network input pixels:
        nx1 = float(L_i) / self.scale_net_to_native + self.pad_x_net
        nx2 = float(R_i) / self.scale_net_to_native + self.pad_x_net
        ny1 = float(T_i) / self.scale_net_to_native + self.pad_y_net
        ny2 = float(B_i) / self.scale_net_to_native + self.pad_y_net

        # 2) Network input pixels -> integer slice indices inside `proto`:
        px1 = max(0, int(math.floor(nx1 * self.proto_scale_x)))
        py1 = max(0, int(math.floor(ny1 * self.proto_scale_y)))
        px2 = min(self.proto_w, int(math.ceil(nx2 * self.proto_scale_x)))
        py2 = min(self.proto_h, int(math.ceil(ny2 * self.proto_scale_y)))

        if px2 <= px1 or py2 <= py1:
            return np.zeros((roi_h, roi_w), dtype=np.uint8)

        # 3) Linear combination of the 32 prototype channels: (32,) dot (32, ph, pw) -> (ph, pw)
        logits = np.tensordot(mc, proto[:, py1:py2, px1:px2], axes=(0, 0))
        # 4) Sigmoid activation -> pixel probabilities in [0.0, 1.0]
        probs = 1.0 / (1.0 + np.exp(-np.clip(logits, -20.0, 20.0)))
        # 5) Resize mask smoothly to native bounding box width & height
        resized = cv2.resize(probs, (roi_w, roi_h), interpolation=cv2.INTER_LINEAR)
        # 6) Convert probabilities to 8-bit binary mask (0 or 255)
        return np.where(resized >= self.mask_threshold, 255, 0).astype(np.uint8)

    # ------------------------------------------------------------------
    # Main background loop (Camera Grab -> GPU Inference -> ROS Publish)
    # ------------------------------------------------------------------
    def loop(self):
        """Continuously grab frames from the ZED camera, run TensorRT segmentation on
        the GPU, and publish the resulting ROS 2 messages until the node shuts down.
        """
        while self.running:
            # Wait for the next stereo frame from the ZED hardware. If a grab fails
            # transiently, retry on the next iteration.
            if self.zed.grab(sl.RuntimeParameters()) != sl.ERROR_CODE.SUCCESS:
                continue

            # Read the hardware timestamp of when the camera shutter actually captured
            # this image (`TIME_REFERENCE.IMAGE`), rather than the current CPU time
            # after USB/GMSL transfer, so all published ROS messages have exact timing.
            t_img_ns = self.zed.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds()
            if t_img_ns > 0:
                now_msg = RclpyTime(nanoseconds=t_img_ns).to_msg()
            else:
                now_msg = self.get_clock().now().to_msg()

            # Copy the rectified left-lens BGRA image into `self.mat_cpu`.
            self.zed.retrieve_image(self.mat_cpu, sl.VIEW.LEFT, sl.MEM.CPU)
            self.zed.retrieve_measure(self.depth_mat, sl.MEASURE.XYZ, sl.MEM.CPU)
            xyz = self.depth_mat.get_data()
            # ── GPU Preprocessing + TensorRT Inference Pipeline ──
            # 1) `cuda_ctx.push()`: bind our GPU context to this background thread.
            # 2) `memcpy_htod_async`: upload raw ZED BGRA bytes from CPU -> GPU (`d_rgba`).
            #    ("htod" = Host-to-Device).
            # 3) `self.pre_fn(...)`: run our CUDA kernel in 16x16 pixel blocks across
            #    a grid large enough to cover `(net_w, net_h)` (`(N + 15) // 16` rounds up).
            #    This writes the letterboxed float32 RGB tensor into `d_in`.
            # 4) `set_tensor_address`: tell TensorRT which GPU memory addresses hold
            #    the input (`d_in`) and the two outputs (`d_det` and `d_proto`).
            # 5) `execute_async_v3`: enqueue neural network execution onto `self.stream`.
            # 6) `memcpy_dtoh_async` (x2): download both output tensors from GPU -> pinned
            #    CPU RAM (`h_det` and `h_proto`). ("dtoh" = Device-to-Host).
            # 7) `stream.synchronize()`: wait here until steps 2..6 have finished on GPU,
            #    then `cuda_ctx.pop()` to release the context cleanly.
            self.cuda_ctx.push()
            cuda.memcpy_htod_async(self.d_rgba, self.mat_cpu.get_data(), self.stream)
            self.pre_fn(
                self.d_rgba,
                self.d_in,
                np.int32(self.native_w),
                np.int32(self.native_h),
                np.int32(self.net_w),
                np.int32(self.net_h),
                block=(16, 16, 1),
                grid=((self.net_w + 15) // 16, (self.net_h + 15) // 16),
                stream=self.stream,
            )
            self.trt_ctx.set_tensor_address(self.in_name, int(self.d_in))
            self.trt_ctx.set_tensor_address(self.det_name, int(self.d_det))
            self.trt_ctx.set_tensor_address(self.proto_name, int(self.d_proto))
            self.trt_ctx.execute_async_v3(self.stream.handle)
            cuda.memcpy_dtoh_async(self.h_det, self.d_det, self.stream)
            cuda.memcpy_dtoh_async(self.h_proto, self.d_proto, self.stream)
            self.stream.synchronize()
            self.cuda_ctx.pop()

            # Reshape flat 1D detection output into a 2D `[N, C]` NumPy table.
            output = self._det_output_as_rows()

            # Prepare empty ROS 2 container messages stamped with this frame's time.
            # Even when 0 strawberries are detected, publishing an empty array lets
            # the viewer know the detector is alive and clears old boxes immediately.
            seg_array_msg = StrawberryDetectionArray()
            seg_array_msg.header.stamp = now_msg
            seg_array_msg.header.frame_id = self.frame_id
            seg_array_msg.image_width = self.native_w
            seg_array_msg.image_height = self.native_h

            det_array_msg = Detection2DArray()
            det_array_msg.header.stamp = now_msg
            det_array_msg.header.frame_id = self.frame_id

            # Decode detections according to whether the engine already ran NMS:
            if self.output_mode == "post_nms":
                decoded = self._decode_post_nms_rows(output)
                if decoded[0] is None:
                    indices = []
                    boxes = coeffs = v_confs = v_classes = None
                else:
                    boxes, coeffs, v_confs, v_classes = decoded
                    # NMS already ran inside TensorRT, so keep every decoded row `0..N-1`.
                    indices = np.arange(len(v_confs), dtype=np.int32)
            else:
                # Raw anchor mode: threshold max class score first, keep top candidates,
                # decode boxes, and run OpenCV Non-Maximum Suppression (`NMSBoxes`) to
                # discard overlapping duplicate boxes on the same strawberry.
                class_scores = output[:, 4:4 + self.num_classes]
                confs = np.max(class_scores, axis=1)
                valid_idx = np.nonzero(confs > self.threshold)[0]
                if len(valid_idx) == 0:
                    indices = []
                    boxes = coeffs = v_confs = v_classes = None
                else:
                    if len(valid_idx) > MAX_CANDIDATES:
                        top_local = np.argpartition(confs[valid_idx], -MAX_CANDIDATES)[-MAX_CANDIDATES:]
                        valid_idx = valid_idx[top_local]
                    boxes, coeffs, v_confs, v_classes = self._decode_raw_seg_candidates(
                        output, valid_idx
                    )
                    indices = cv2.dnn.NMSBoxes(
                        boxes.tolist(), v_confs.tolist(), self.threshold, self.nms_iou
                    )

            # For each surviving strawberry detection, reconstruct its pixel mask and
            # pack both ROS messages (`Detection2D` and `StrawberryDetection`).
            tf_msgs = []
            if boxes is not None and len(indices) > 0:
                proto = self._proto_output_as_chw()
                for raw_i in np.array(indices).flatten()[:MAX_DETECTIONS]:
                    # Convert floating-point [Left, Top, Width, Height] box into integer
                    # pixel bounds [L_i, T_i, R_i, B_i] clamped strictly inside the frame
                    # `[0 .. native_w] x [0 .. native_h]`.
                    L_r, T_r, W_r, H_r = boxes[raw_i]
                    L_i = max(0, min(self.native_w, int(math.floor(float(L_r)))))
                    T_i = max(0, min(self.native_h, int(math.floor(float(T_r)))))
                    R_i = max(0, min(self.native_w, int(math.ceil(float(L_r + W_r)))))
                    B_i = max(0, min(self.native_h, int(math.ceil(float(T_r + H_r)))))
                    W_i = R_i - L_i
                    H_i = B_i - T_i
                    # Skip degenerate tiny 1-2 px boxes at the very edge of the image.
                    if W_i <= 2 or H_i <= 2:
                        continue

                    cls = int(v_classes[raw_i])
                    conf = float(v_confs[raw_i])
                    cls_name = CLASS_NAMES.get(cls, f"class_{cls}")

                    # Build the cropped binary segmentation mask (`mono8`: 0 or 255)
                    # of shape `(H_i, W_i)` for this strawberry.
                    mask_u8 = self._decode_instance_mask(
                        coeffs[raw_i], proto, L_i, T_i, R_i, B_i
                    )
                    mx=int(W_i*0.30)
                    my=int(H_i*0.30)
                    x1_c, x2_c= L_i + mx, R_i-mx
                    y1_c, y2_c= T_i + my , B_i - my
                    if x2_c -x1_c <4:
                        cx= (L_i + R_i )//2
                        x1_c, x2_c= max(0, cx-2), min(self.native_w, cx + 2)
                    if y2_c -y1_c < 4:
                        cy=(T_i + B_i)//2
                        y1_c, y2_c=max(0, cy-2), min(self.native_h, cy+2)
                    #mask_in=cv2.erode(mask_u8, np.ones((5,5), np.uint8))
                    #if np.count_nonzero(mask_in)< 10:
                     #   mask_in=mask_u8
                    #zone = xyz[T_i:B_i, L_i:R_i, :3]
                    #values = zone[mask_in>0]
                    zone=xyz[y1_c:y2_c, x1_c:x2_c, :3]
                    values = zone.reshape(-1,3)
                    values = values[np.isfinite(values).all(axis=1)]
                    dist   =  np.linalg.norm(values, axis=1)

                    valid_dist_mask = dist > 0
                    dist = dist[valid_dist_mask]
                    dist   = float(np.median(dist)) if len(dist)>5 else float("nan") 

                    if math.isfinite(dist):
                        px, py, pz = np.median(values[valid_dist_mask], axis=0)
                        tf_msg = TransformStamped()
                        tf_msg.header.stamp = now_msg
                        tf_msg.header.frame_id = self.frame_id
                        tf_msg.child_frame_id = f"strawberry_{len(tf_msgs)}"
                        tf_msg.transform.translation.x = float(px)
                        tf_msg.transform.translation.y = float(py)
                        tf_msg.transform.translation.z = float(pz)
                        tf_msg.transform.rotation.w = 1.0
                        tf_msgs.append(tf_msg)
                    # 1) Populate standard ROS `vision_msgs/Detection2D` (center + size + class):
                    det = Detection2D()
                    det.header.stamp = now_msg
                    det.header.frame_id = self.frame_id
                    det.bbox.center.position.x = float(L_i + W_i * 0.5)
                    det.bbox.center.position.y = float(T_i + H_i * 0.5)
                    det.bbox.size_x = float(W_i)
                    det.bbox.size_y = float(H_i)
                    hyp = ObjectHypothesisWithPose()
                    hyp.hypothesis.class_id = cls_name
                    hyp.hypothesis.score = conf
                    det.results.append(hyp)
                    det_array_msg.detections.append(det)

                    # 2) Populate our custom `StrawberryDetection` message (same header +
                    #    bbox layout as ArmorKeypoint.msg) plus the cropped `mono8` mask.
                    #    Top-left corner (L_i, T_i) and size (W_i, H_i) are recovered
                    #    directly from (bbox_cx, bbox_cy, bbox_w, bbox_h) with zero loss.
                    smsg = StrawberryDetection()
                    smsg.header.stamp = now_msg
                    smsg.header.frame_id = self.frame_id
                    smsg.class_id = cls
                    smsg.class_name = cls_name
                    smsg.confidence = conf
                    smsg.bbox_cx = float(L_i + W_i * 0.5)
                    smsg.bbox_cy = float(T_i + H_i * 0.5)
                    smsg.bbox_w = float(W_i)
                    smsg.bbox_h = float(H_i)
                    smsg.dist = dist
                    smsg.mask = self.bridge.cv2_to_imgmsg(mask_u8, "mono8")
                    smsg.mask.header.stamp = now_msg
                    smsg.mask.header.frame_id = self.frame_id
                    seg_array_msg.detections.append(smsg)

             # Publish segmentation detections, 2D bounding boxes, and TF frames on every frame.
            if tf_msgs:
                self.tf_broadcaster.sendTransform(tf_msgs)
            self.seg_pub.publish(seg_array_msg)
            self.bbox_pub.publish(det_array_msg)

            # Publish optional IMU and sparse latched CameraInfo (on frame 0, 60, 120, ...).
            if self.publish_imu:
                self._publish_imu(now_msg)
            if self.camera_info_every > 0 and self.frame_count % self.camera_info_every == 0:
                self._publish_camera_info(now_msg)

            # Publish raw ZED left camera frame (`bgra8`) every `publish_image_every`
            # frames so `strawberry_viewer_node.py` can draw detections on top of it.
            if self.publish_image_every > 0 and self.frame_count % self.publish_image_every == 0:
                img_msg = self.bridge.cv2_to_imgmsg(self.mat_cpu.get_data(), "bgra8")
                img_msg.header.stamp = now_msg
                img_msg.header.frame_id = self.frame_id
                self.img_pub.publish(img_msg)

            self.frame_count += 1

    # ------------------------------------------------------------------
    # Auxiliary sensor publishers & cleanup
    # ------------------------------------------------------------------
    def _publish_imu(self, now_msg):
        """Read the ZED camera's built-in IMU (accelerometer, gyroscope, and fused
        3D orientation) and publish a standard `sensor_msgs/Imu` message.

        Details:
          - ZED reports angular velocity in degrees/sec, while ROS `sensor_msgs/Imu`
            requires radians/sec (`np.deg2rad`).
          - On the first valid reading, we store `self.initial_orientation` and compute
            all subsequent orientations relative to that startup quaternion by multiplying
            `conjugate(q_initial) * q_current` (Hamilton quaternion product).
        """
        sensors_data = sl.SensorsData()
        if self.zed.get_sensors_data(sensors_data, sl.TIME_REFERENCE.CURRENT) != sl.ERROR_CODE.SUCCESS:
            return

        imu_data = sensors_data.get_imu_data()
        if not imu_data.is_available:
            return

        accel = np.array(imu_data.get_linear_acceleration())
        gyro = np.array(imu_data.get_angular_velocity())
        gyro_rad = np.deg2rad(gyro)

        q_curr = np.array(imu_data.get_pose().get_orientation().get())
        norm = float(np.linalg.norm(q_curr))
        if abs(norm - 1.0) > 0.1:
            return  # Skip if IMU quaternion is not yet initialized (norm != 1).

        if self.initial_orientation is None:
            self.initial_orientation = q_curr.copy()

        # Conjugate of a unit quaternion [x, y, z, w] is [-x, -y, -z, w], which
        # represents the inverse 3D rotation.
        qi = self.initial_orientation
        qci = np.array([-qi[0], -qi[1], -qi[2], qi[3]])

        w1, x1, y1, z1 = qci[3], qci[0], qci[1], qci[2]
        w2, x2, y2, z2 = q_curr[3], q_curr[0], q_curr[1], q_curr[2]

        # Quaternion multiplication q_rel = q_init_inv * q_curr:
        dw = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
        dx = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
        dy = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2
        dz = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2

        # Re-normalize to unit length to prevent floating-point drift:
        nd = math.sqrt(dw * dw + dx * dx + dy * dy + dz * dz)
        if nd < 1e-6:
            dw, dx, dy, dz = 1.0, 0.0, 0.0, 0.0
        else:
            dw /= nd
            dx /= nd
            dy /= nd
            dz /= nd

        imu_msg = Imu()
        imu_msg.header.frame_id = self.imu_frame_id
        imu_msg.header.stamp = now_msg
        imu_msg.orientation.w = float(dw)
        imu_msg.orientation.x = float(dx)
        imu_msg.orientation.y = float(dy)
        imu_msg.orientation.z = float(dz)
        imu_msg.orientation_covariance[0] = 0.001
        imu_msg.angular_velocity.x = float(gyro_rad[0])
        imu_msg.angular_velocity.y = float(gyro_rad[1])
        imu_msg.angular_velocity.z = float(gyro_rad[2])
        # Covariance[0] = -1.0 is the ROS convention meaning "covariance unknown":
        imu_msg.angular_velocity_covariance[0] = -1.0
        imu_msg.linear_acceleration.x = float(accel[0])
        imu_msg.linear_acceleration.y = float(accel[1])
        imu_msg.linear_acceleration.z = float(accel[2])
        imu_msg.linear_acceleration_covariance[0] = -1.0
        self.zed_pub.publish(imu_msg)

    def _publish_camera_info(self, now_msg):
        """Stamp the pre-built `CameraInfo` message with the current frame timestamp
        and publish it on `/camera_info`.
        """
        self.cam_info_msg.header.stamp = now_msg
        self.cam_info_pub.publish(self.cam_info_msg)

    def destroy_node(self):
        """Graceful shutdown hook called when Ctrl+C is pressed:
        stops the background `loop()` thread, releases hardware access to the ZED
        camera (`self.zed.close()`), and destroys the ROS 2 node.
        """
        self.running = False
        try:
            self.cuda_ctx.push()
            self.cuda_ctx.pop()
        except Exception:
            pass
        self.zed.close()
        super().destroy_node()


def main():
    """Entry point: initialize ROS 2 Python client library, start the detector node,
    keep it alive with `rclpy.spin`, and ensure clean shutdown on exit/Ctrl+C.
    """
    rclpy.init()
    node = ZedStrawberryDetectorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
