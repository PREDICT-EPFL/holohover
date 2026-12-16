# Holohover

## Updates
* Sep 20: create a new branch for time-optimal motion planning
* Oct 1: add puck simulation, collision detector, lqr emergency stop
  TODO:
    - check initialization (initial state, initial state ref, etc)
    - check collision performance
    - upgrade emergency stop (so far emergency stop NOT= stop since simulation environment, e.g., no friction)
    
## ROS2 Setup

[![DOI](https://img.shields.io/badge/DOI-10.48550/arXiv.2409.13334-green.svg)](https://doi.org/10.48550/arXiv.2409.13334) [![Preprint](https://img.shields.io/badge/Preprint-arXiv-blue.svg)](https://arxiv.org/abs/2409.13334) [![Funding](https://img.shields.io/badge/Grant-NCCR%20Automation%20(51NF40\_225155)-90e3dc.svg)](https://nccr-automation.ch/)

This repository contains the ROS2 packages necessary to run the Holohover system.

## Setup

The ROS2 system is designed to run on Docker containers. The image and the docker compose stack (Fast DDS discovery server, Foxglove bridge and workspace) live in [`docker/`](docker/) and are managed with the `./holohover` tool:

```bash
./holohover build   # build the image and compile the ROS2 packages
./holohover up      # start the discovery server, the foxglove bridge (ws://localhost:8765) and the workspace
./holohover shell   # open a sourced shell in the workspace container
./holohover -h      # all commands
```

### Radxas (onboard computers)

The hovercrafts' Radxas run their own image ([`docker/radxa/`](docker/radxa/), linux/arm64, ROS 2 ros-base with the drivers, navigation and control packages). Nothing is compiled on the Radxas: the image is cross-built on the lab PC and `setup` ships it to them together with a copy of `src/`.

Before the first `setup` of a robot, give the lab PC ssh access to it, once per robot (asks for the Radxa password). `./holohover radxa` runs ssh non-interactively, so without this `setup`, `start`, etc. fail with `Permission denied (publickey,password)`:

```bash
ssh-copy-id ubuntu@192.168.0.108    # on the lab PC, for each robot IP in RADXA_HOSTS (docker/.env)
```

Then, on the lab PC:

```bash
./holohover radxa qemu              # once per boot of the lab PC: lets docker build arm64 images (QEMU)
./holohover radxa build             # cross-build the image (slow the first time, cached afterwards)
./holohover radxa setup h3          # send the image to h3 (registry on the lab PC) and copy src/ to it
./holohover radxa setup h3 --update # only re-sync src/ (rsync: changed files only)
./holohover radxa start h3          # run the flight controller (RADXA_LAUNCH); run it again to restart
./holohover radxa logs h3           # follow its output; also: status, shell, stop
```

On the Radxa, `setup` creates `~/holohover-<distro>/` with three folders: `src/` (the copy), `data/` (ROS logs) and `docker/`, which holds the onboard compose file ([`docker/radxa/docker-compose.onboard.yml`](docker/radxa/docker-compose.onboard.yml)) and a `.env` with the hovercraft name, image, discovery server and launch. `start`/`stop` run `docker compose up -d`/`down` in that `docker/` folder, so on the robot itself `cd ~/holohover-lyrical/docker && docker compose up -d` does the same. The compose file mounts the copied `src/` at `/root/ros2_ws/src/holohover`, so you can edit files on the robot or try a small `colcon build` in the container (`./holohover radxa shell h3`; lost when the container is recreated, and heavy packages like `holohover_common` run out of memory on the Radxa). The image is compiled with `--symlink-install`, so its installed config, launch and Python files are links into that mounted `src/`: after editing them, `setup --update` and `start` are enough. C++ changes and new files for good need `build` and a full `setup`.

Hovercraft IPs, user, launch file, lab PC IP and registry port are set in `docker/.env` (`RADXA_*`, `LAB_PC_IP`, `REGISTRY_PORT`). Also once per Radxa (besides `ssh-copy-id`): add `"insecure-registries": ["<LAB_PC_IP>:5000"]` to `/etc/docker/daemon.json` (or use `./holohover radxa setup --no-registry`, which sends the whole image over ssh).

## Packages Overview

Below is a summary of the packages in this repository. For detailed information, consult the README files within each package.

- **`holohover_firmware`**: Firmware for the ESP32 used in the earlier version of the hovercraft.
- **`holohover_common`**: Shared code and utilities for other packages.  
- **`holohover_control`**: Nodes for controlling a single hovercraft, including control signal generation for System Identification.
- **`holohover_dmpc`**: Implementation of the DMPC distributed controller.
- **`holohover_drivers`**: Code for the Radxa SBCs to control motors and interface with sensors.
- **`holohover_mpc`**: Code for the MPC controller of a single hovercraft.
- **`holohover_msgs`**: Custom ROS2 message definitions.
- **`holohover_navigation`**: Pose estimation using an Extended Kalman Filter (EKF).
- **`holohover_planner`**: Planners publishing a `HolohoverPlan` for a controller: the shot MPC planner of the air hockey.
- **`holohover_simulator`**: Multibody physics simulator for experiments with multiple hovercraft.
- **`holohover_utils`**: Interface nodes, RViz configurations, launch files, and other utilities.  
- **`micro_ros`**: Submodules for Micro-ROS integration, including [Micro-ROS Agent](https://github.com/micro-ROS/micro-ROS-Agent) and [Micro-ROS Messages](https://github.com/micro-ROS/micro_ros_msgs).
- **`mocap_optitrack`**: Submodule for Optitrack motion capture integration, sourced from [PREDICT-EPFL](https://github.com/PREDICT-EPFL/mocap_optitrack).

> **Note**: The `holohover_firmware` and `micro_ros` packages are relevant only for older hovercraft versions.

## Submodules

This repository includes the following submodules:

- **`LAOPT`**
- **`mocap_optitrack`**
- **`micro_ros`**:
  - `micro_ros_msgs`
  - `micro_ros_agent`
  - `micro_ros_espidf_component`

## Citing our Work

To cite our work in other academic papers, please use the following BibTex entry:
```
@INPROCEEDINGS{stomberg2025,
  author={Stomberg, Gösta and Schwan, Roland and Grillo, Andrea and Jones, Colin N. and Faulwasser, Timm},
  booktitle={International Conference on Robotics and Automation (ICRA)}, 
  title={Cooperative distributed model predictive control for embedded systems: Experiments with hovercraft formations}, 
  year={2025}}
```

## License

BSD 2-Clause
