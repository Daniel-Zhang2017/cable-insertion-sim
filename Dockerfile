FROM osrf/ros:jazzy-desktop

# install extra: gazebo harmonic, ros_gz, urdfdom_py, python, git, mesa OpenGL utils
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz \
    ros-jazzy-ur-description \
    ros-jazzy-urdfdom-py \
    python3 \
    git \
    curl \
    ca-certificates \
    mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# workspace
WORKDIR /ws
COPY . /ws/cable-insertion-sim

ENV ROS_DOMAIN_ID=0
ENV DISPLAY=:0
ENV QT_QPA_PLATFORM=xcb