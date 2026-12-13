# ~/robot_docker/Dockerfile  ->  docker build -t robot:humble .
FROM dustynv/ros:humble-ros-base-l4t-r32.7.1
RUN grep -rl "packages.ros.org" /etc/apt/sources.list /etc/apt/sources.list.d/ 2>/dev/null | xargs -r rm -f ; \
    apt-get update && apt-get install -y --no-install-recommends \
        python3-pip git nano \
    && pip3 install pyserial \
    && rm -rf /var/lib/apt/lists/*
RUN echo 'if [ -f /opt/ros/humble/install/setup.bash ]; then source /opt/ros/humble/install/setup.bash; else source /opt/ros/humble/setup.bash; fi' >> /root/.bashrc \
 && echo 'export ROS_DOMAIN_ID=42' >> /root/.bashrc \
 && echo 'export ROS_LOCALHOST_ONLY=0' >> /root/.bashrc \
 && echo '[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash' >> /root/.bashrc
WORKDIR /ros2_ws
