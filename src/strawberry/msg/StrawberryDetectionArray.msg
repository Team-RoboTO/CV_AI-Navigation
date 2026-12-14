# Custom ROS 2 message published once per camera frame on `/detector/strawberries`.
# Groups all strawberries detected in the same ZED frame so the viewer can render
# them synchronously. If no strawberries are visible, `detections` is an empty array `[]`.

std_msgs/Header header

# Width and height (in pixels) of the native ZED camera frame that produced these detections
uint32 image_width
uint32 image_height

# List of all detected strawberries (with their bounding boxes and cropped masks) in this frame
StrawberryDetection[] detections
