# syntax=docker/dockerfile:1
# Holohover ROS 2 workspace image (amd64 / PC).
# Build context is the repository root, see docker/docker-compose.yml.
# Build args are set in docker/.env and passed by docker-compose.yml (no defaults here: single source of truth;
# compose checks they are set). Each ARG is declared just before its first use so changing it only rebuilds
# from there: ROS_DISTRO (base image), QUILL/CASADI/PIQP_VERSION (third-party libs), MAKE_JOBS (third-party libs + colcon), COLCON_WORKERS (colcon).
ARG ROS_DISTRO
FROM osrf/ros:${ROS_DISTRO}-desktop
ARG ROS_DISTRO

ENV DEBIAN_FRONTEND=noninteractive
# Ubuntu 26.04 enforces PEP 668; allow pip (and rosdep's pip keys) system-wide.
# Fine in a single-purpose container: pip installs to /usr/local, apt's files are untouched
ENV PIP_BREAK_SYSTEM_PACKAGES=1
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install --no-install-recommends -y \
        build-essential \
        cmake \
        git \
        libbox2d-dev \
        libeigen3-dev \
        libgpiod-dev \
        libmatio-dev \
        libyaml-cpp-dev \
        pybind11-dev \
        python3-dev \
        python3-pyqtgraph \
        ros-${ROS_DISTRO}-foxglove-bridge \
        ros-${ROS_DISTRO}-rosbag2-storage-mcap \
        xterm \
    && rm -rf /var/lib/apt/lists/*

# Third-party libraries built from source (pinned to the versions of the previous holohover image)
ARG QUILL_VERSION
ARG CASADI_VERSION
# Empty = skipped (see docker/.env); holohover_common needs PIQP
ARG PIQP_VERSION
# Parallel compilers per build, also caps the colcon build below (each compiler can take ~2 GB of RAM)
ARG MAKE_JOBS
COPY docker/scripts/install_deps.sh /tmp/install_deps.sh
RUN QUILL_VERSION=${QUILL_VERSION} CASADI_VERSION=${CASADI_VERSION} PIQP_VERSION=${PIQP_VERSION} \
        MAKE_JOBS=${MAKE_JOBS} bash /tmp/install_deps.sh \
    && rm /tmp/install_deps.sh

COPY docker/scripts/entrypoint.sh /usr/local/bin/holohover-entrypoint
COPY docker/scripts/setup.bash /root/setup.bash
COPY docker/scripts/check_optitrack.py /usr/local/bin/check-optitrack
RUN chmod +x /usr/local/bin/holohover-entrypoint /usr/local/bin/check-optitrack \
    && echo "source /root/setup.bash" >> /root/.bashrc

# Python packages from pip (numpy stays the apt one, 2.x on Lyrical)
COPY src/holohover_planner/requirements.txt /tmp/planner_requirements.txt
RUN apt-get update && apt-get install --no-install-recommends -y python3-pip \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m pip install --no-cache-dir -r /tmp/planner_requirements.txt \
    && rm /tmp/planner_requirements.txt

# Puck identification (holohover_simulator/identification): the locked packages of its uv.lock in a venv
# in /opt, so the mounted source never gets a root-owned .venv. Run with `identify <command> BAG`,
# see docker/scripts/identify.
# Lyrical (Ubuntu 26.04) has Python 3.14, which meets requires-python (>= 3.11) and has wheels for every
# locked package: use it instead of the 3.12 of .python-version (no interpreter download, no second Python).
ARG UV_VERSION=0.8.22
# No image-wide UV_PROJECT_ENVIRONMENT: each project names its own venv (here and in its wrapper script),
# so a `uv sync` in one project never rewrites the venv of another.
ENV UV_PYTHON=/usr/bin/python3 \
    UV_PYTHON_DOWNLOADS=never
COPY src/holohover_simulator/identification/pyproject.toml src/holohover_simulator/identification/uv.lock /tmp/identification/
RUN pip install --no-cache-dir uv==${UV_VERSION} \
    && cd /tmp/identification && UV_PROJECT_ENVIRONMENT=/opt/identification-venv uv sync --frozen --no-cache \
    && rm -rf /tmp/identification
COPY docker/scripts/identify /usr/local/bin/identify
RUN chmod +x /usr/local/bin/identify

# Python simulator (holohover_simulator/python-sim): same scheme, venv in /opt/python-sim-venv, run with
# `python-sim <command>` (see docker/scripts/python-sim). Its third-party packages (jax, ...) only depend on
# the lock, so they are installed here; holohover_planner/holohover_control (editable) after COPY src below.
COPY src/holohover_simulator/python-sim/pyproject.toml src/holohover_simulator/python-sim/uv.lock /tmp/python-sim/
RUN cd /tmp/python-sim && UV_PROJECT_ENVIRONMENT=/opt/python-sim-venv uv sync --frozen --no-cache \
        --no-install-package holohover-planner --no-install-package holohover-control \
    && rm -rf /tmp/python-sim
COPY docker/scripts/python-sim /usr/local/bin/python-sim
RUN chmod +x /usr/local/bin/python-sim

# Compile the ROS 2 packages of this repository
# Each C++ compiler process can take ~2 GB, so cap the parallelism (at most
# COLCON_WORKERS x MAKE_JOBS compilers at once); unbounded it exhausts RAM
# and freezes the host. Override with --build-arg on machines with more RAM.
ARG COLCON_WORKERS
WORKDIR /root/ros2_ws
COPY src src/holohover
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && MAKEFLAGS="-j${MAKE_JOBS}" colcon build --symlink-install \
        --parallel-workers ${COLCON_WORKERS}

# python-sim's own packages, editable from /root/ros2_ws/src/holohover (the mounted source at run time)
RUN cd src/holohover/holohover_simulator/python-sim \
    && UV_PROJECT_ENVIRONMENT=/opt/python-sim-venv uv sync --frozen --no-cache

# /root/ros2_ws is the devcontainer's folder: src/ (mounted source) and data/ side by side.
# data/ points at /root/data (docker/data mounted), so every /root/data path keeps working
RUN ln -s /root/data /root/ros2_ws/data

ENTRYPOINT ["/usr/local/bin/holohover-entrypoint"]
CMD ["bash"]
