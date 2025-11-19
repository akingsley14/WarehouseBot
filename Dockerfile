# -------------------------------------------------------------------
# MIT License
# Copyright (c) 2020 Hongrui Zheng
# -------------------------------------------------------------------

FROM ros:foxy

SHELL ["/bin/bash", "-c"]

# -------------------------------------------------------------------
# 1. Add sourcing to bashrc (ensures environment is always available)
# -------------------------------------------------------------------
RUN echo "source /opt/ros/foxy/setup.bash" >> /root/.bashrc && \
    echo "source /sim_ws/install/setup.bash" >> /root/.bashrc

# -------------------------------------------------------------------
# 2. System dependencies and ROS Nav2 installation
# -------------------------------------------------------------------
RUN apt-get update --fix-missing && \
    apt-get install -y \
        git \
        nano \
        vim \
        python3-pip \
        libeigen3-dev \
        tmux \
        ros-foxy-rviz2 \
        ros-foxy-navigation2 \
        ros-foxy-nav2-bringup \
        ros-foxy-nav2-map-server \
        ros-foxy-nav2-amcl && \
    apt-get -y dist-upgrade


# -------------------------------------------------------------------
# 3. Python dependencies (for f1tenth_gym)
# -------------------------------------------------------------------
RUN pip3 install --no-cache-dir transforms3d

# -------------------------------------------------------------------
# 4. Install f1tenth_gym (Python simulation library)
# -------------------------------------------------------------------
RUN git clone https://github.com/f1tenth/f1tenth_gym.git /f1tenth_gym && \
    pip3 install -e /f1tenth_gym

# -------------------------------------------------------------------
# 5. ROS2 workspace and package build
# -------------------------------------------------------------------
RUN mkdir -p /sim_ws/src/f1tenth_gym_ros
COPY . /sim_ws/src/f1tenth_gym_ros

WORKDIR /sim_ws

RUN source /opt/ros/foxy/setup.bash && \
    apt-get update --fix-missing && \
    rosdep install -i --from-path src --rosdistro foxy -y && \
    colcon build --symlink-install

# -------------------------------------------------------------------
# 6. Final environment setup
# -------------------------------------------------------------------
WORKDIR /sim_ws
ENTRYPOINT ["/bin/bash"]

