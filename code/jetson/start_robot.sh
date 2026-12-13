#!/bin/bash
# Jetson: tao container ros2 va chay ngay bringup (driver Uno + lidar + TF)
docker run -it --rm --name ros2 \
  --runtime nvidia --network host --ipc host --privileged \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v ~/cyclonedds.xml:/cyclonedds.xml \
  -v /dev:/dev -v ~/ros2_ws:/ros2_ws \
  robot:humble bash -ic "ros2 launch /ros2_ws/launch/bringup.launch.py"
