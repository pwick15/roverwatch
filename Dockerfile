# roverwatch simulation environment: ROS 2 + Nav2 + 2D simulator.
# Part 1: ROS 2 + Nav2. Part 2: Flatland and pedsim, built from source.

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

# Our one change to Flatland: DiffDrive publishes odometry velocity in world
# axes, so anything reading it (the supervisor's stopping distance, Nav2) saw
# the wrong forward speed whenever the robot wasn't facing +x. After rosdep, so
# editing the patch doesn't redo the apt layer.
COPY docker/patches/flatland-odom-body-frame.patch /tmp/
RUN git -C src/flatland apply /tmp/flatland-odom-body-frame.patch

# One package at a time, 2 compiler jobs: full parallelism runs out of memory
# on the 8 GB Mac. Release build; tests off (we only patch one line of Flatland).
RUN source /opt/ros/humble/setup.bash \
    && MAKEFLAGS=-j2 colcon build --parallel-workers 1 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

# ---- Part 2b: pedsim (from source) -------------------------------------------
# Moves the simulated people with the social force model. stephenadhi's port is
# the original ROS 2 (Humble) port. Own block so changes here don't force a
# Flatland rebuild.
ARG PEDSIM_REPO=https://github.com/stephenadhi/pedsim_ros.git
ARG PEDSIM_COMMIT=09cf5d40e28636165f90050d63c0c5eb52641387
RUN git init -q src/pedsim_ros \
    && git -C src/pedsim_ros fetch -q --depth 1 ${PEDSIM_REPO} ${PEDSIM_COMMIT} \
    && git -C src/pedsim_ros checkout -q FETCH_HEAD

# Our one change to pedsim: Helbing (2000) contact forces, so people can't walk
# through each other or the robot. Kept as a patch so the change is reviewable.
COPY docker/patches/pedsim-contact-force.patch /tmp/
RUN git -C src/pedsim_ros apply /tmp/pedsim-contact-force.patch

# Keep only the core: pedsim (libpedsim), pedsim_msgs, pedsim_srvs, pedsim_utils,
# pedsim_simulator. Skipped:
#   pedsim_gazebo_plugin, pedsim_rviz_plugin - Gazebo / GUI, not used
#   pedsim_visualizer - depends on dynamic_reconfigure, a ROS 1 package
#   pedsim_ros        - metapackage listing a pedsim_sensors that doesn't exist
#   pedsim_tf2        - publishes TF frames per person; the bridge won't need them
RUN touch src/pedsim_ros/{pedsim_gazebo_plugin,pedsim_rviz_plugin,pedsim_visualizer,pedsim_ros,pedsim_tf2}/COLCON_IGNORE

# pedsim_simulator links Qt5 (for its signal/slot event system, no GUI) and
# Boost program_options, but its package.xml doesn't declare them, so rosdep
# can't find them. Installed by name instead.
RUN apt-get update \
    && apt-get install -y --no-install-recommends qtbase5-dev libboost-program-options-dev \
    && rosdep install --from-paths src/pedsim_ros --ignore-src --rosdistro humble -y \
    && rm -rf /var/lib/apt/lists/*

# --packages-up-to: build pedsim_simulator and what it needs, leave Flatland alone.
RUN source /opt/ros/humble/setup.bash \
    && MAKEFLAGS=-j2 colcon build --parallel-workers 1 --packages-up-to pedsim_simulator \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

# ---- Part 3: our own packages --------------------------------------------------
# MCAP rosbag storage, so recordings open directly in Foxglove; matplotlib for
# analysis/plots.py. Here rather than Part 1 so adding them didn't force a
# Flatland/pedsim rebuild.
RUN apt-get update \
    && apt-get install -y --no-install-recommends ros-humble-rosbag2-storage-mcap python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

# Last, because it changes most often: editing our code only reruns these lines.
COPY roverwatch_core src/roverwatch/roverwatch_core
COPY roverwatch_msgs src/roverwatch/roverwatch_msgs
COPY roverwatch_ros src/roverwatch/roverwatch_ros
COPY roverwatch_sim src/roverwatch/roverwatch_sim
RUN source /opt/ros/humble/setup.bash \
    && colcon build --packages-select roverwatch_core roverwatch_msgs roverwatch_ros roverwatch_sim

# Our entrypoint also sources /ws/install, so the packages built above are
# visible to `ros2` (the base image's entrypoint only sources /opt/ros).
COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh
COPY --chmod=755 docker/record_demo.sh /usr/local/bin/record_demo
COPY --chmod=755 docker/run_experiments.sh /usr/local/bin/run_experiments
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
