# Custom ROS 2 message representing ONE detected strawberry and its segmentation mask.
# Mirrors ArmorKeypoint.msg style; all pixel coordinates refer to the native ZED image.

std_msgs/Header header
int32 class_id
string class_name
float32 confidence
float32 bbox_cx
float32 bbox_cy
float32 bbox_w
float32 bbox_h
float32 dist
# Binary instance mask (mono8: 0 = background, 255 = strawberry) cropped to the bbox above:
# top-left = (bbox_cx - bbox_w/2, bbox_cy - bbox_h/2), size = (bbox_w x bbox_h)
sensor_msgs/Image mask
