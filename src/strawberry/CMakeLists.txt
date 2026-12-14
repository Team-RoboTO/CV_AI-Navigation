cmake_minimum_required(VERSION 3.10)
project(strawberry)

#######################
## Find dependencies ##
#######################

# Core ROS 2 CMake build system and IDL message generator:
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Standard ROS 2 message packages used inside our custom .msg files:
# - std_msgs    : provides std_msgs/Header
# - sensor_msgs : provides sensor_msgs/Image (for the cropped binary mask)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

########################
## Generate messages  ##
########################

# Compile our custom .msg definitions into C++ and Python (`from strawberry.msg import ...`)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/StrawberryDetection.msg"
  "msg/StrawberryDetectionArray.msg"
  DEPENDENCIES std_msgs sensor_msgs
)

#############
## Install ##
#############

# Copy YAML configuration files into install/strawberry/share/strawberry/config/
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Copy launch files into install/strawberry/share/strawberry/launch/
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install Python nodes as executable programs into install/strawberry/lib/strawberry/
# so `ros2 run strawberry zed_strawberry_detector.py` and `ros2 launch` can run them.
install(PROGRAMS
  zed_strawberry_detector.py
  strawberry_viewer_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Export runtime message support so downstream packages/nodes can read strawberry.msg
ament_export_dependencies(rosidl_default_runtime)

ament_package()
