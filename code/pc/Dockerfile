# ~/pc_docker/Dockerfile  ->  docker build -t pc:humble .
FROM osrf/ros:humble-desktop
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-slam-toolbox ros-humble-nav2-map-server \
      ros-humble-teleop-twist-keyboard \
    && rm -rf /var/lib/apt/lists/*
RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc \
 && echo 'export ROS_DOMAIN_ID=42' >> /root/.bashrc \
 && echo 'export ROS_LOCALHOST_ONLY=0' >> /root/.bashrc
WORKDIR /maps
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-navigation2 ros-humble-nav2-bringup python3-scipy \
    && rm -rf /var/lib/apt/lists/*
