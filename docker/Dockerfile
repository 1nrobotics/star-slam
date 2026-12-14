# star-slam runtime image: ROS1 Noetic + our star_slam package (ros/star_slam), and FAST_LIO, Voxel-SLAM,
# HBA and BALM from the pinned submodules.
# Build context is the repository root (see `star build`).
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-eigen-conversions \
        ros-noetic-tf ros-noetic-rosbag \
        libeigen3-dev libpcl-dev python3-dev python3-catkin-tools \
        python3-numpy python3-psutil libceres-dev \
    && rm -rf /var/lib/apt/lists/*

# GTSAM 4.0.3 is the version Voxel-SLAM's README asks for; Ubuntu 20.04 has no package for it.
# System Eigen (the one PCL uses) and no -march=native, so the image runs on any x86-64 host.
RUN apt-get update && apt-get install -y --no-install-recommends git libboost-all-dev libtbb-dev \
    && rm -rf /var/lib/apt/lists/* \
    && git clone --depth 1 --branch 4.0.3 https://github.com/borglab/gtsam.git /tmp/gtsam \
    && cmake -S /tmp/gtsam -B /tmp/gtsam/build -DCMAKE_BUILD_TYPE=Release \
        -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
        -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=OFF \
        -DGTSAM_BUILD_PYTHON=OFF -DGTSAM_INSTALL_MATLAB_TOOLBOX=OFF \
    && cmake --build /tmp/gtsam/build -j"$(nproc)" --target install \
    && ldconfig && rm -rf /tmp/gtsam

WORKDIR /catkin_ws
COPY docker/livox_ros_driver_msgs src/livox_ros_driver
COPY third_party/livox_ros_driver/livox_ros_driver/msg src/livox_ros_driver/msg
COPY third_party/FAST_LIO src/FAST_LIO
# The Voxel-SLAM repository holds two packages; only the Livox/CustomMsg one is built.
COPY third_party/Voxel-SLAM/VoxelSLAM src/voxel_slam
# HBA: offline hierarchical bundle adjustment. Its visualize target includes Ceres headers (libceres-dev).
COPY third_party/HBA src/HBA
# BALM2 is used by star_slam as a header library (not built as a package).
COPY third_party/BALM/include /opt/upstream/BALM/include
COPY third_party/BALM/src/benchmark/bavoxel.hpp /opt/upstream/BALM/src/benchmark/bavoxel.hpp
COPY third_party/BALM/LICENSE /opt/upstream/BALM/LICENSE
COPY ros/star_slam src/star_slam
COPY patches /patches
# Apply patches/<package>/*.patch to the matching submodule copy, if any.
RUN set -e; for d in /patches/*/; do [ -d "$d" ] || continue; pkg=$(basename "$d"); \
        for p in "$d"*.patch; do [ -e "$p" ] || continue; echo "apply $p"; \
            patch -d "src/$pkg" -p1 --forward < "$p"; done; done

RUN . /opt/ros/noetic/setup.sh \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build --no-status -j"$(nproc)" \
    && . devel/setup.sh && rosrun star_slam star_slam_selftest

# FAST_LIO writes Log/ and PCD/ under its source dir (ROOT_DIR); the entrypoint
# points them at the mounted run directory.
# Runs as the host user (docker run --user); allow the Log/PCD symlinks to be created.
RUN cd /catkin_ws/src/FAST_LIO && mv Log Log.upstream && rm -rf PCD && chmod 777 .
COPY docker/entrypoint.sh /entrypoint.sh
COPY docker/ros /star_ros
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
