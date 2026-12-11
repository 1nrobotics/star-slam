# star-slam runtime image: ROS1 Noetic + FAST_LIO built from the pinned submodule.
# Build context is the repository root (see `star build`).
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-eigen-conversions \
        ros-noetic-tf ros-noetic-rosbag \
        libeigen3-dev libpcl-dev python3-dev python3-catkin-tools \
        python3-numpy python3-psutil \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws
COPY docker/livox_ros_driver_msgs src/livox_ros_driver
COPY third_party/livox_ros_driver/livox_ros_driver/msg src/livox_ros_driver/msg
COPY third_party/FAST_LIO src/FAST_LIO
COPY patches /patches
# Apply patches/<package>/*.patch to the matching submodule copy, if any.
RUN set -e; for d in /patches/*/; do [ -d "$d" ] || continue; pkg=$(basename "$d"); \
        for p in "$d"*.patch; do [ -e "$p" ] || continue; echo "apply $p"; \
            patch -d "src/$pkg" -p1 --forward < "$p"; done; done

RUN . /opt/ros/noetic/setup.sh \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build --no-status -j"$(nproc)"

# FAST_LIO writes Log/ and PCD/ under its source dir (ROOT_DIR); the entrypoint
# points them at the mounted run directory.
# Runs as the host user (docker run --user); allow the Log/PCD symlinks to be created.
RUN cd /catkin_ws/src/FAST_LIO && mv Log Log.upstream && rm -rf PCD && chmod 777 .
COPY docker/entrypoint.sh /entrypoint.sh
COPY docker/ros /star_ros
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
