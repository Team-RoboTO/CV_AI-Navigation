1. compila pacchetto
colcon build --packages-select strawberry --symlink-install
source install/setup.bash

2. launch file insieme
ros2 launch strawberry strawberry.launch.py

alternativamente
#terminale 1 zed+modello
ros2 run strawberry zed_strawberry_detectory.py --ros-args \ --params-file install/autoaim/config/zed_strawberry.yaml

#terminale 2 viewer node
ros2 run strawberry strawberry_viewer_node.py

3) 
ros2 topic hz /detector/strawberries
ros2 topic echo /detector/strawberries_bbox --once


rm -rf build/strawberry install/strawberry

sudo systemctl restart zed_x_daemon.service 
sudo systemctl status zed_x_daemon.service --no-pager

