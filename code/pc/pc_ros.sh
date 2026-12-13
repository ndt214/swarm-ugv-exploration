#!/bin/bash
# PC: tao container pcros (SLAM, Nav2, RViz, teleop) dung Cyclone DDS
xhost +local:root > /dev/null
docker run -it --rm --name pcros \
  --network host --ipc host --privileged \
  -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v ~/cyclonedds.xml:/cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v /dev/dri:/dev/dri \
  -v ~/maps:/maps \
  pc:humble bash
