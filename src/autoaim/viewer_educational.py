#!/usr/bin/env python3
"""Educational viewer: subscribe to ROS images/detections and draw boxes/corners."""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from autoaim.msg import ArmorKeypointArray


class EducationalViewer(Node):
    def __init__(self):
        super().__init__('viewer_educational')
        self.bridge = CvBridge()
        self.latest_detections = None
        self.latest_image = None
        self.last_published_stamp = None
        self.create_subscription(ArmorKeypointArray, '/detector/armors_keypoints',
                                 self.on_detections, qos_profile_sensor_data)
        self.create_subscription(Image, '/yolo/debug_image',
                                 self.on_image, qos_profile_sensor_data)
        self.image_pub = self.create_publisher(Image, '/tracker/debug_image', qos_profile_sensor_data)
        self.get_logger().info('Viewer ready: RViz2 Image topic is /tracker/debug_image')

    def on_detections(self, msg):
        # Remember the most recent armor detections.
        self.latest_detections = msg
        self.draw_if_ready()

    def on_image(self, msg):
        # 1) Convert the ROS Image message into an OpenCV image.
        self.latest_image = msg
        self.draw_if_ready()

    def draw_if_ready(self):
        msg = self.latest_image
        if msg is None:
            return
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8').copy()

        # 2) Only draw detections belonging to this exact image frame.
        #    Matching timestamps prevent stale overlays.
        det_msg = self.latest_detections
        if det_msg is None or det_msg.header.stamp != msg.header.stamp:
            return  # Wait until both messages have the same timestamp.
        frame_id = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if frame_id == self.last_published_stamp:
            return
        self.last_published_stamp = frame_id
        if det_msg is not None:
            for armor in det_msg.detections:
                # 3) Bounding box: center + size -> top-left and bottom-right.
                x1 = int(armor.bbox_cx - armor.bbox_w / 2)
                y1 = int(armor.bbox_cy - armor.bbox_h / 2)
                x2 = int(armor.bbox_cx + armor.bbox_w / 2)
                y2 = int(armor.bbox_cy + armor.bbox_h / 2)
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 255), 2)
                label = f'{armor.class_name} {armor.confidence:.2f}'
                cv2.putText(frame, label, (x1, max(20, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

                # 4) Corner order: [TLx, TLy, TRx, TRy, BRx, BRy, BLx, BLy].
                points = np.array(armor.keypoints_xy, dtype=np.float32).reshape(4, 2)
                valid = list(armor.keypoint_valid)
                for j, (x, y) in enumerate(points):
                    if valid[j]:
                        cv2.circle(frame, (int(x), int(y)), 5, (255, 0, 255), -1)
                        cv2.putText(frame, ('TL', 'TR', 'BR', 'BL')[j],
                                    (int(x) + 6, int(y) - 6),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 255), 1)
                for j in range(4):
                    next_index = (j + 1) % 4
                    if valid[j] and valid[next_index]:
                        a = tuple(points[j].astype(int))
                        b = tuple(points[next_index].astype(int))
                        cv2.line(frame, a, b, (255, 0, 255), 1)

        # 5) Convert annotated OpenCV image to ROS Image for RViz2.
        output = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        output.header = msg.header
        self.image_pub.publish(output)


def main():
    rclpy.init()
    node = EducationalViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
