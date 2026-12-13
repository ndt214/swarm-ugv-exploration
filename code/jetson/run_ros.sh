#!/bin/bash
# Jetson: tao container ros2, chi mo shell (build, test serial, test_straight.py)
docker run -it --rm --name ros2 \
  --runtime nvidia --network host --ipc host --privileged \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v ~/cyclonedds.xml:/cyclonedds.xml \
  -v /dev:/dev -v ~/ros2_ws:/ros2_ws \
  robot:humble bash
