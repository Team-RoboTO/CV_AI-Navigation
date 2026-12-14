"""Adapt the existing ZED debug stream for Isaac ROS AprilTag."""
from copy import deepcopy
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo


class Bridge(Node):
    def __init__(self):
        super().__init__('apriltag_zed_bridge')
        self.bridge = CvBridge()
        self.info = None
        self.images = self.create_publisher(Image, '/apriltag_input/image', 1)
        self.infos = self.create_publisher(CameraInfo, '/apriltag_input/camera_info', 1)
        self.create_subscription(CameraInfo, '/camera_info', self.on_info,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Image, '/yolo/debug_image', self.on_image, 1)

    def on_info(self, msg):
        self.info = msg

    def on_image(self, msg):
        if self.info is None:
            return
        if (msg.width, msg.height) != (self.info.width, self.info.height):
            self.get_logger().error('Image and calibration dimensions differ', throttle_duration_sec=5)
            return
        rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        image = self.bridge.cv2_to_imgmsg(rgb, encoding='rgb8')
        image.header = msg.header
        info = deepcopy(self.info)
        info.header = msg.header
        self.infos.publish(info)
        self.images.publish(image)


if __name__ == '__main__':
    cv2.setNumThreads(1)
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
