# roverwatch simulation environment: ROS 2 + Nav2 + 2D simulator.
# Part 1: ROS 2 + Nav2. Part 2: Flatland (done), pedsim (todo), built from source.

# Humble, not Jazzy: the only ROS 2 ports of Flatland and pedsim target Humble.
# ros-base = no GUI tools (we run headless); already includes colcon and rosdep.
# Multi-arch image, so it runs natively as arm64 on the M1.
FROM ros:humble-ros-base-jammy

ARG DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# ---- Part 1: Nav2 (prebuilt binaries) ----------------------------------------
#   navigation2   - Nav2: planning and path following (the untrusted planner)
#   nav2-bringup  - ready-made launch files and default parameters for Nav2
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        git \
    && rm -rf /var/lib/apt/lists/*

# ROS workspace: source in src/, colcon puts build output in build/ and install/.
WORKDIR /ws

# ---- Part 2a: Flatland (from source) -----------------------------------------
# 2D physics (Box2D) + simulated LiDAR. NU-IDEAS-Lab fork: native ROS 2 Humble,
# maintained, CI on Humble. Pinned to a commit so rebuilds are identical.
ARG FLATLAND_REPO=https://github.com/NU-IDEAS-Lab/flatland.git
ARG FLATLAND_COMMIT=0917fa23a6af27ce17b5abbac158bfa60ebbd53e
RUN git init -q src/flatland \
    && git -C src/flatland fetch -q --depth 1 ${FLATLAND_REPO} ${FLATLAND_COMMIT} \
    && git -C src/flatland checkout -q FETCH_HEAD

# Skip the GUI packages (headless, and the slowest to compile). `flatland` is a
# metapackage that only bundles the others but depends on flatland_viz, so it
# goes too. COLCON_IGNORE makes both colcon and rosdep skip a package.
RUN touch src/flatland/{flatland,flatland_viz,flatland_rviz_plugins}/COLCON_IGNORE

# rosdep reads each package.xml and apt-installs what's missing (OpenCV, Lua,
# Boost...). --ignore-src: don't try to install packages that are in src/.
# No `rosdep update`: it fetches from raw.githubusercontent.com, which this
# network blocks. The base image ships a rosdep database fixed at the base
# image's version, which resolves everything we need and keeps rebuilds identical.
RUN apt-get update \
    && rosdep install --from-paths src --ignore-src --rosdistro humble -y \
    && rm -rf /var/lib/apt/lists/*

# One package at a time, 2 compiler jobs: full parallelism runs out of memory
# on the 8 GB Mac. Release build; tests off since we don't change Flatland.
RUN source /opt/ros/humble/setup.bash \
    && MAKEFLAGS=-j2 colcon build --parallel-workers 1 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

# Our entrypoint also sources /ws/install, so the packages built above are
# visible to `ros2` (the base image's entrypoint only sources /opt/ros).
COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
