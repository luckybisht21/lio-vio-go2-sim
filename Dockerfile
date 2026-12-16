FROM osrf/ros:humble-desktop-full

# Basic build tooling + deps FAST-LIO / VINS-Fusion / go2_ros2_sdk need
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    python3-pip \
    python3-colcon-common-extensions \
    python3-rosdep \
    build-essential \
    cmake \
    libpcl-dev \
    libeigen3-dev \
    libceres-dev \
    libopencv-dev \
    ros-humble-robot-localization \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-image-tools \
    ros-humble-vision-msgs \
    clang \
    portaudio19-dev \
    && rm -rf /var/lib/apt/lists/*

# Packages we had to install by hand (Gazebo sim, controllers, sensors, VINS libs)
RUN apt-get update && apt-get install -y \
    ros-humble-velodyne-description \
    ros-humble-velodyne-gazebo-plugins \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-plugins \
    ros-humble-ros2controlcli \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-gazebo-ros2-control \
    ros-humble-controller-manager \
    ros-humble-joint-state-broadcaster \
    ros-humble-xacro \
    ros-humble-joint-state-publisher \
    ros-humble-pcl-ros \
    ros-humble-pcl-conversions \
    ros-humble-rqt-image-view \
    libatlas-base-dev \
    libsuitesparse-dev \
    libcxsparse3 \
    libgoogle-glog-dev \
    libgflags-dev \
    python3-venv \
    mesa-utils \
    && rm -rf /var/lib/apt/lists/*

RUN git clone --depth 1 --branch 2.2.0 https://github.com/ceres-solver/ceres-solver.git /opt/ceres-solver \
    && mkdir /opt/ceres-solver/build && cd /opt/ceres-solver/build \
    && cmake .. -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF \
    && make -j2 install && ldconfig

RUN pip3 install --no-cache-dir evo

# rosdep already initialized in the base image, just update it
RUN rosdep update || true

WORKDIR /ros2_ws

# Source ROS2 on every shell entry
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc
RUN echo "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi" >> /root/.bashrc

CMD ["bash"]
