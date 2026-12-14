#!/usr/bin/env python3

import os
import cv2
import numpy as np
import pyzed.sl as sl
import pycuda.driver as cuda
import tensorrt as trt
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from autoaim.msg import ArmorKeypoint, ArmorKeypointArray

MODEL_PATH = os.environ.get('AUTOAIM_ENGINE_PATH',
    '/workspaces/isaac_ros-dev/AI-models/yolov26_keypoints.engine')
CLASS_NAMES = {0: 'blue_armor', 1: 'grey_armor', 2: 'red_armor'}
CORNER_NAMES = ['TL', 'TR', 'BR', 'BL']
NUM_CORNERS = 4


def letterbox(frame, size):
    """Resize while preserving aspect ratio; fill the empty area with gray."""
    height, width = frame.shape[:2]
    scale = min(size / width, size / height)
    new_width = round(width * scale)
    new_height = round(height * scale)
    left = (size - new_width) // 2
    top = (size - new_height) // 2
    image = np.full((size, size, 3), 114, dtype=np.uint8)
    resized = cv2.resize(frame, (new_width, new_height))
    image[top:top + new_height, left:left + new_width] = resized
    return image, scale, left, top


class TensorRTModel:
    """Small wrapper around the same TensorRT/PyCUDA API as the original node."""
    def __init__(self, path):
        cuda.init()
        self.cuda_context = cuda.Device(0).make_context()
        try:
            logger = trt.Logger(trt.Logger.WARNING)
            trt.init_libnvinfer_plugins(logger, '')
            with open(path, 'rb') as file:
                self.engine = trt.Runtime(logger).deserialize_cuda_engine(file.read())
            if self.engine is None:
                raise RuntimeError('TensorRT could not load the engine: ' + path)
            self.context = self.engine.create_execution_context()
            self.input_name = self.engine.get_tensor_name(0)
            self.output_name = self.engine.get_tensor_name(1)
            input_shape = tuple(self.engine.get_tensor_shape(self.input_name))
            self.output_shape = tuple(self.engine.get_tensor_shape(self.output_name))
            if (len(input_shape) != 4 or input_shape[0] != 1 or input_shape[1] != 3
                    or input_shape[2] != input_shape[3] or min(input_shape) <= 0
                    or any(x <= 0 for x in self.output_shape)):
                raise RuntimeError('This demo requires a static NCHW RGB engine')
            if len(self.output_shape) != 3:
                raise RuntimeError('Expected a single [1, rows, channels] pose output')
            self.size = input_shape[2]
            self.input_host = cuda.pagelocked_empty(int(np.prod(input_shape)), np.float32)
            self.output_host = cuda.pagelocked_empty(int(np.prod(self.output_shape)), np.float32)
            self.input_gpu = cuda.mem_alloc(self.input_host.nbytes)
            self.output_gpu = cuda.mem_alloc(self.output_host.nbytes)
            self.stream = cuda.Stream()
            self.context.set_tensor_address(self.input_name, int(self.input_gpu))
            self.context.set_tensor_address(self.output_name, int(self.output_gpu))
        finally:
            self.cuda_context.pop()

    def infer(self, image):
        """Convert BGR image to normalized NCHW
        (NCHW is a tensor format used in deep learning to describe how image data is organized in memory) 
        RGB and execute the engine.
        N — Batch size: number of images processed together.
        C — Channels: number of color channels (usually 3: RGB).
        H — Height: image height in pixels.
        W — Width: image width in pixels."""
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        chw = np.transpose(rgb, (2, 0, 1)).astype(np.float32) / 255.0
        np.copyto(self.input_host, chw.ravel())
        self.cuda_context.push()
        '''CPU for the frame -> Gpu for the inference of the model -> image with annotations on CPU'''
        try:
            cuda.memcpy_htod_async(self.input_gpu, self.input_host, self.stream)
            if not self.context.execute_async_v3(self.stream.handle):
                raise RuntimeError('TensorRT inference failed')
            cuda.memcpy_dtoh_async(self.output_host, self.output_gpu, self.stream)
            self.stream.synchronize()
        finally:
            self.cuda_context.pop()
        return self.output_host.reshape(self.output_shape).copy()

    def close(self):
        self.cuda_context.push()
        try:
            self.stream.synchronize()
            self.input_gpu.free()
            self.output_gpu.free()
        finally:
            self.cuda_context.pop()
            self.cuda_context.detach()


def decode_detections(output, confidence, iou, scale, left, top, width, height):
    """Return (box LTWH, corner [4,3], class, confidence) tuples.

    Handles original model's post-NMS [1,300,18] and raw YOLO pose outputs.
    """
    rows = output[0]
    if rows.shape[-1] == 18:             # x1,y1,x2,y2,score,class,4*(x,y,score)
        mode = 'post_nms'
    elif rows.shape[0] == 18:
        rows = rows.T
        mode = 'post_nms'
    else:
        mode = 'raw'
        if rows.shape[0] < rows.shape[1]:
            rows = rows.T

    if mode == 'post_nms':
        rows = rows[np.isfinite(rows).all(axis=1) & (rows[:, 4] >= confidence)]
        if len(rows) == 0:
            return []
        # Some exports use 0..1 normalized output coordinates.
        normalized = np.max(np.abs(rows[:, :4])) <= 2.0
        # Model input size follows the image scaling: pixels are handled below.
        candidate_boxes = rows[:, :4].copy()
        candidate_corners = rows[:, 6:18].reshape(-1, 4, 3).copy()
        candidate_scores = rows[:, 4]
        candidate_classes = rows[:, 5].astype(int)
        if normalized:
            # The engine's input square size is width*scale for landscape ZED frames.
            input_size = round(max(width, height) * scale)
            candidate_boxes *= input_size
        if np.max(np.abs(candidate_corners[:, :, :2])) <= 2.0:
            input_size = round(max(width, height) * scale)
            candidate_corners[:, :, :2] *= input_size
        boxes = np.column_stack([candidate_boxes[:, 0], candidate_boxes[:, 1],
                                  candidate_boxes[:, 2] - candidate_boxes[:, 0],
                                  candidate_boxes[:, 3] - candidate_boxes[:, 1]])
        indices = range(len(rows))       # TensorRT already performed NMS.
    else:
        num_classes = rows.shape[1] - 4 - NUM_CORNERS * 3
        if num_classes <= 0:
            raise RuntimeError('Unsupported raw YOLO pose output shape')
        scores = rows[:, 4:4 + num_classes]
        candidate_classes = scores.argmax(axis=1)
        candidate_scores = scores.max(axis=1)
        selected = np.flatnonzero(np.isfinite(candidate_scores) & (candidate_scores >= confidence))
        if len(selected) == 0:
            return []
        selected = selected[np.argsort(candidate_scores[selected])[-80:]]
        rows = rows[selected]
        candidate_classes = candidate_classes[selected]
        candidate_scores = candidate_scores[selected]
        xywh = rows[:, :4]
        boxes = np.column_stack([xywh[:, 0] - xywh[:, 2] / 2,
                                 xywh[:, 1] - xywh[:, 3] / 2,
                                 xywh[:, 2], xywh[:, 3]])
        candidate_corners = rows[:, 4 + num_classes:].reshape(-1, 4, 3).copy()
        indices = np.array(cv2.dnn.NMSBoxes(boxes.tolist(), candidate_scores.tolist(),
                                              confidence, iou)).reshape(-1)

    detections = []
    for index in list(indices)[:30]:
        x, y, w, h = map(float, boxes[index])
        x1 = np.clip((x - left) / scale, 0, width)
        y1 = np.clip((y - top) / scale, 0, height)
        x2 = np.clip((x + w - left) / scale, 0, width)
        y2 = np.clip((y + h - top) / scale, 0, height)
        if x2 - x1 <= 1 or y2 - y1 <= 1:
            continue
        corners = candidate_corners[index].copy()
        corners[:, 0] = np.clip((corners[:, 0] - left) / scale, 0, width)
        corners[:, 1] = np.clip((corners[:, 1] - top) / scale, 0, height)
        detections.append(((x1, y1, x2 - x1, y2 - y1), corners,
                           int(candidate_classes[index]), float(candidate_scores[index])))
    return detections


class EducationalDetector(Node):
    def __init__(self):
        super().__init__('zed_detector_educational')
        self.declare_parameter('engine_path', MODEL_PATH)
        self.declare_parameter('confidence', 0.30)
        self.declare_parameter('nms_iou', 0.20)
        self.declare_parameter('fps', 30)
        self.bridge = CvBridge()

        # 1. Load the model, then start the ZED camera.
        self.model = TensorRTModel(str(self.get_parameter('engine_path').value))
        self.camera = sl.Camera()
        settings = sl.InitParameters()
        settings.camera_resolution = sl.RESOLUTION.SVGA
        settings.camera_fps = int(self.get_parameter('fps').value)
        settings.depth_mode = sl.DEPTH_MODE.NONE
        status = self.camera.open(settings)
        if status != sl.ERROR_CODE.SUCCESS:
            self.model.close()
            raise RuntimeError(f'Cannot open ZED camera: {status}')
        self.image_buffer = sl.Mat()

        # 2. Publish the raw image and two types of detection messages.
        self.image_pub = self.create_publisher(Image, '/yolo/debug_image', qos_profile_sensor_data)
        self.box_pub = self.create_publisher(Detection2DArray, '/detector/armors', qos_profile_sensor_data)
        self.corner_pub = self.create_publisher(ArmorKeypointArray, '/detector/armors_keypoints', qos_profile_sensor_data)
        self.timer = self.create_timer(0.01, self.process_frame)
        self.get_logger().info('Educational ZED + TensorRT detector running')

    def process_frame(self):
        # A. Read an image from the ZED left camera.
        if self.camera.grab() != sl.ERROR_CODE.SUCCESS:
            return
        self.camera.retrieve_image(self.image_buffer, sl.VIEW.LEFT, sl.MEM.CPU)
        frame = cv2.cvtColor(self.image_buffer.get_data(), cv2.COLOR_BGRA2BGR)
        height, width = frame.shape[:2]
        stamp = self.get_clock().now().to_msg()

        # B. Prepare an input image and run the model.
        prepared, scale, left, top = letterbox(frame, self.model.size)
        output = self.model.infer(prepared)

        # C. Convert TensorRT output to bounding boxes and corners.
        detections = decode_detections(
            output, float(self.get_parameter('confidence').value),
            float(self.get_parameter('nms_iou').value),
            scale, left, top, width, height)
        boxes_msg = Detection2DArray()
        boxes_msg.header.stamp = stamp
        boxes_msg.header.frame_id = 'camera_color_optical_frame'
        corners_msg = ArmorKeypointArray()
        corners_msg.header = boxes_msg.header
        corners_msg.image_width = width
        corners_msg.image_height = height
        corners_msg.keypoint_order = CORNER_NAMES

        for (x, y, w, h), points, class_id, score in detections:
            box = Detection2D()
            box.header = boxes_msg.header
            box.bbox.center.position.x = float(x + w / 2)
            box.bbox.center.position.y = float(y + h / 2)
            box.bbox.size_x = float(w)
            box.bbox.size_y = float(h)
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = str(class_id)
            hypothesis.hypothesis.score = score
            box.results.append(hypothesis)
            boxes_msg.detections.append(box)

            armor = ArmorKeypoint()
            armor.header = boxes_msg.header
            armor.class_id = class_id
            armor.class_name = CLASS_NAMES.get(class_id, str(class_id))
            armor.confidence = score
            armor.bbox_cx, armor.bbox_cy = float(x + w / 2), float(y + h / 2)
            armor.bbox_w, armor.bbox_h = float(w), float(h)
            armor.keypoints_xy = points[:, :2].reshape(-1).astype(float).tolist()
            armor.keypoint_scores = points[:, 2].astype(float).tolist()
            armor.keypoint_valid = (points[:, 2] >= 0.05).tolist()
            corners_msg.detections.append(armor)

        # D. Publish the same timestamp on all 3 topics for the educational viewer.
        image_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        image_msg.header = boxes_msg.header
        self.image_pub.publish(image_msg)
        self.box_pub.publish(boxes_msg)
        self.corner_pub.publish(corners_msg)

    def destroy_node(self):
        if hasattr(self, 'camera'):
            self.camera.close()
        if hasattr(self, 'model'):
            self.model.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = EducationalDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
