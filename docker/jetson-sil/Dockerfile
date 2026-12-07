# Cloud SIL image for issue #4.
#
# The vehicle's ZED Box runs this stack natively on JetPack 6 (Ubuntu 22.04,
# ROS 2 Humble). This image is the x86 build of that stack. BASE_IMAGE is an
# argument so a later L4T build can pass a Jetson base without rewriting the
# file. The ROS apt line assumes Ubuntu 22.04 (jammy), which is both the
# default base and JetPack 6.
#
# ZED SDK 5.5.1 is what opens the Isaac Sim 6.2 stream on this host. The ZED
# Box is on SDK 5.1.0, and its wrapper fork refuses any SDK newer than 5.1.
# This image therefore builds Stereolabs zed-ros2-wrapper v5.5.0, the same
# commit the sim host already used. The vehicle's depth_confidence and
# depth_texture_conf values are applied from jetson_sil_bringup.

ARG BASE_IMAGE=nvidia/cuda:12.8.0-devel-ubuntu22.04
FROM ${BASE_IMAGE}

ARG ZED_SDK_URL=https://download.stereolabs.com/zedsdk/5.5.1/cu12/ubuntu22
ARG WRAPPER_REPO=https://github.com/stereolabs/zed-ros2-wrapper.git
ARG WRAPPER_REF=431dcf4b1ea39caf894ca6ea294437437dbdb034
ARG DETECTION_REPO=https://github.com/VFS-Go-Aero/visual-obstacle-detection.git
ARG DETECTION_REF=cba2f42e08ad3876550d8a421542888be1426d89
ARG ZED_MSGS_REPO=https://github.com/stereolabs/zed-ros2-interfaces.git
ARG ZED_MSGS_REF=5.5.0

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C \
    ROS_DISTRO=humble \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility,video \
    CMAKE_PREFIX_PATH=/usr/local/zed \
    LD_LIBRARY_PATH=/usr/local/zed/lib:/usr/local/cuda/lib64

RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates \
        curl \
        gnupg \
        git \
        wget \
        zstd \
        sudo \
        lsb-release \
        build-essential \
        cmake \
        python3 \
        python3-pip \
        python3-numpy \
        libpng-dev \
        libgomp1 \
        libusb-1.0-0 \
        udev \
    && rm -rf /var/lib/apt/lists/*

# skip_cuda: the base image already provides CUDA 12.8, which this SDK build expects.
RUN wget -q -O /tmp/zed_sdk.run "${ZED_SDK_URL}" \
    && chmod +x /tmp/zed_sdk.run \
    && /tmp/zed_sdk.run -- silent skip_tools skip_cuda \
    && rm -f /tmp/zed_sdk.run \
    && ln -sf /lib/x86_64-linux-gnu/libusb-1.0.so.0 /usr/lib/x86_64-linux-gnu/libusb-1.0.so

RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
        > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        ros-humble-desktop \
        ros-humble-mavros \
        ros-humble-mavros-extras \
        ros-humble-mavros-msgs \
        ros-humble-sensor-msgs-py \
        ros-humble-tf2-sensor-msgs \
        ros-humble-rmw-fastrtps-cpp \
        ros-humble-nmea-msgs \
        ros-humble-geographic-msgs \
        ros-humble-robot-localization \
        ros-humble-backward-ros \
        ros-humble-image-transport-plugins \
        ros-humble-xacro \
        ros-humble-robot-state-publisher \
        ros-humble-diagnostic-updater \
    && /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/ros_ws
RUN . /opt/ros/humble/setup.sh \
    && mkdir -p src \
    && git init src/zed-ros2-wrapper \
    && git -C src/zed-ros2-wrapper remote add origin "${WRAPPER_REPO}" \
    && git -C src/zed-ros2-wrapper fetch --depth 1 origin "${WRAPPER_REF}" \
    && git -C src/zed-ros2-wrapper checkout --detach FETCH_HEAD \
    && rm -rf src/zed-ros2-wrapper/.git \
    && git init /tmp/visual-obstacle-detection \
    && git -C /tmp/visual-obstacle-detection remote add origin "${DETECTION_REPO}" \
    && git -C /tmp/visual-obstacle-detection fetch --depth 1 origin "${DETECTION_REF}" \
    && git -C /tmp/visual-obstacle-detection checkout --detach FETCH_HEAD \
    && mv /tmp/visual-obstacle-detection/visual_obstacle_detection src/visual_obstacle_detection \
    && mv /tmp/visual-obstacle-detection/launch_files src/launch_files \
    && rm -rf /tmp/visual-obstacle-detection \
    && git init src/zed-ros2-interfaces \
    && git -C src/zed-ros2-interfaces remote add origin "${ZED_MSGS_REPO}" \
    && git -C src/zed-ros2-interfaces fetch --depth 1 origin "refs/tags/${ZED_MSGS_REF}" \
    && git -C src/zed-ros2-interfaces checkout --detach FETCH_HEAD \
    && rm -rf src/zed-ros2-interfaces/.git

RUN apt-get update && apt-get install -y --no-install-recommends \
        nlohmann-json3-dev \
        ros-humble-zed-description \
    && rm -rf /var/lib/apt/lists/*

COPY jetson_sil_bringup /opt/ros_ws/src/jetson_sil_bringup
COPY entrypoint.sh /opt/ros_ws/entrypoint.sh

RUN . /opt/ros/humble/setup.sh \
    && colcon build --packages-skip zed_debug --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && chmod +x /opt/ros_ws/entrypoint.sh \
    && rm -rf /opt/ros_ws/build /opt/ros_ws/log

ENTRYPOINT ["/opt/ros_ws/entrypoint.sh"]
CMD ["bash"]
