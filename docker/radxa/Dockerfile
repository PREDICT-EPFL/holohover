# syntax=docker/dockerfile:1
# Holohover onboard image for the Radxas (linux/arm64): ROS 2 ros-base + the packages that run on a hovercraft
# (flight controller / mouse sensor drivers, navigation, LQR control). Replaces Dockerfile.pibase of the old
# holohover-docker repository.
# Cross-built on the lab PC through QEMU and shipped to the Radxas with `./holohover radxa build|setup`,
# see docker/radxa/docker-compose.yml. Build args come from docker/.env (passed by the compose file).
# Nothing is compiled on the Radxas (1 GB of RAM): the workspace is compiled here.
ARG ROS_DISTRO
FROM ros:${ROS_DISTRO}-ros-base
ARG ROS_DISTRO

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# ros-base has rclcpp/rclpy, tf2_ros, tf2_geometry_msgs and the message packages; add the system libraries.
# libgpiod is 2.x on Ubuntu 26.04, holohover_drivers selects its v2 code path (needs the GPIO character
# device uAPI v2, Linux >= 5.10 on the Radxa).
RUN apt-get update && apt-get install --no-install-recommends -y \
        build-essential \
        cmake \
        git \
        gpiod \
        libeigen3-dev \
        libgpiod-dev \
        libyaml-cpp-dev \
        pybind11-dev \
        python3-dev \
        python3-numpy \
        python3-yaml \
        ros-${ROS_DISTRO}-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

# Third-party libraries built from source: holohover_common needs CasADi and PIQP (Quill is only for
# holohover_dmpc, not built here). Under QEMU this is the slow step, it is cached after the first build.
ARG CASADI_VERSION
ARG PIQP_VERSION
ARG MAKE_JOBS
COPY docker/scripts/install_deps.sh /tmp/install_deps.sh
RUN CASADI_VERSION=${CASADI_VERSION} PIQP_VERSION=${PIQP_VERSION} \
        MAKE_JOBS=${MAKE_JOBS} bash /tmp/install_deps.sh \
    && rm /tmp/install_deps.sh

COPY docker/scripts/entrypoint.sh /usr/local/bin/holohover-entrypoint
COPY docker/scripts/setup.bash /root/setup.bash
RUN chmod +x /usr/local/bin/holohover-entrypoint \
    && echo "source /root/setup.bash" >> /root/.bashrc

# Onboard packages and their dependencies (RADXA_PACKAGES in docker/.env). --symlink-install: launch, config and
# python files in install/ are links into src/holohover, where `./holohover radxa start` mounts the src/ copied
# by `radxa setup [--update]`, so those edits need no rebuild. build/ stays (installed python files link into
# it), only the object files are dropped. C++ changes and new files need `radxa build` + `radxa setup`.
ARG RADXA_PACKAGES
ARG COLCON_WORKERS
WORKDIR /root/ros2_ws
COPY src src/holohover
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && MAKEFLAGS="-j${MAKE_JOBS}" colcon build --symlink-install \
        --parallel-workers ${COLCON_WORKERS} \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        --packages-up-to ${RADXA_PACKAGES} \
    && find build -name '*.o' -delete && rm -rf log

WORKDIR /root/data
ENTRYPOINT ["/usr/local/bin/holohover-entrypoint"]
CMD ["bash"]
