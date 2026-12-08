"""Simulation plus Nav2: send the robot goals and it drives among the people.

Run: ros2 launch roverwatch_sim nav.launch.py
Goal: ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
        "{pose: {header: {frame_id: map}, pose: {position: {x: 6.5, y: 4.5}, orientation: {w: 1.0}}}}"
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from roverwatch_sim.launch_util import include


def generate_launch_description():
    share = FindPackageShare("roverwatch_sim")
    sim_time = {"use_sim_time": True}  # everything runs on Flatland's /clock
    return LaunchDescription(
        [
            include("roverwatch_sim", "sim.launch.py"),
            # Localisation stand-in. Flatland's odom is drift-free and its odom frame
            # is the world origin, which is also the map origin, so map == odom.
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=["--frame-id", "map", "--child-frame-id", "odom"],
            ),
            Node(
                package="nav2_map_server",
                executable="map_server",
                parameters=[sim_time, {"yaml_filename": PathJoinSubstitution([share, "worlds", "room", "map.yaml"])}],
            ),
            # map_server is a lifecycle node: this moves it to active at startup.
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_map",
                parameters=[sim_time, {"autostart": True, "node_names": ["map_server"]}],
            ),
            # Planner, controller, behaviours, BT navigator, velocity smoother.
            include(
                "nav2_bringup",
                "navigation_launch.py",
                params_file=PathJoinSubstitution([share, "config", "nav2.yaml"]),
                use_sim_time="true",
                autostart="true",
            ),
            Node(package="roverwatch_sim", executable="cmd_vel_relay", parameters=[sim_time]),
        ]
    )
