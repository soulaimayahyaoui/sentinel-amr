# Reproducible ROS 2 Humble + Gazebo environment for Sentinel AMR.
#   docker build -t sentinel-amr -f docker/Dockerfile .
#   ./docker/run.sh
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-gazebo-ros-pkgs \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        ros-humble-slam-toolbox \
        ros-humble-robot-localization \
        ros-humble-xacro \
        ros-humble-joint-state-publisher-gui \
        ros-humble-teleop-twist-keyboard \
        python3-colcon-common-extensions \
        python3-numpy \
        python3-pytest \
        python3-yaml \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /sentinel_ws
COPY src/ src/

RUN source /opt/ros/humble/setup.bash && \
    colcon build --symlink-install --event-handlers console_direct+

RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc && \
    echo 'source /sentinel_ws/install/setup.bash' >> /root/.bashrc && \
    echo 'source /usr/share/gazebo/setup.sh' >> /root/.bashrc

CMD ["bash"]
