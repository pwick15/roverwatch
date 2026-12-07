# roverwatch simulation environment: ROS 2 + Nav2 + 2D simulator.
# Part 1: ROS 2 + Nav2. Part 2 (todo): Flatland + pedsim built from source.

# Humble, not Jazzy: the only ROS 2 ports of Flatland and pedsim target Humble.
# ros-base = no GUI tools (we run headless); already includes colcon and rosdep.
# Multi-arch image, so it runs natively as arm64 on the M1.
FROM ros:humble-ros-base-jammy

ARG DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

#   navigation2   - Nav2: planning and path following (the untrusted planner)
#   nav2-bringup  - ready-made launch files and default parameters for Nav2
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        git \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws

# No ENTRYPOINT: the base image's entrypoint already sources
# /opt/ros/humble/setup.bash, so `docker run roverwatch ros2 ...` works.
