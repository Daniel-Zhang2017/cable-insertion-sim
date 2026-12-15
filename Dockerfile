FROM osrf/ros:jazzy-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz \
    ros-jazzy-ur-description \
    git \
    curl \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY . /ws/cable-insertion-sim

ENV ROS_DOMAIN_ID=0
ENV QT_QPA_PLATFORM=xcb
