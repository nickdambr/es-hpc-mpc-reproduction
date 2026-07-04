# OpenVINS (ROS 2 Humble) image for ES-HPC-MPC Phase-2 VIO validation (Mode A).
# Builds OpenVINS into the image so the environment is reproducible from one tag.
#   docker build -t esvio:humble vio/
# See the top-level README.md for the full build/run workflow.
FROM osrf/ros:humble-desktop

SHELL ["/bin/bash", "-lc"]
ENV DEBIAN_FRONTEND=noninteractive
# Limit per-package compile parallelism to keep the peak RAM low (ov_msckf is heavy).
ENV MAKEFLAGS="-j2"

# OpenVINS dependencies + ROS2 mcap bag storage + python eval tooling.
RUN apt-get update && apt-get install -y --no-install-recommends \
        git nano ca-certificates \
        libeigen3-dev libceres-dev \
        python3-pip \
        ros-humble-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir rosbags evo

# Fetch and build OpenVINS (ov_core, ov_init, ov_msckf + ov_eval for ATE/RPE).
WORKDIR /catkin_ws/src
RUN git clone --depth 1 https://github.com/rpng/open_vins.git
WORKDIR /catkin_ws
RUN source /opt/ros/humble/setup.bash \
 && colcon build --packages-up-to ov_msckf ov_eval \
        --parallel-workers 1 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release

# Auto-source ROS + the OpenVINS workspace in interactive shells.
RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc \
 && echo 'source /catkin_ws/install/setup.bash' >> /root/.bashrc

WORKDIR /data
CMD ["bash"]
