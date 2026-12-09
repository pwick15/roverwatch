"""Simulation plus Nav2, with the supervisor between Nav2 and the wheels.

Run: ros2 launch roverwatch_sim nav.launch.py [supervisor:=true|false] [fault:=none|rogue|freeze|lidar_dropout]
Goal: ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
        "{pose: {header: {frame_id: map}, pose: {position: {x: 6.5, y: 4.5}, orientation: {w: 1.0}}}}"

Command path:  Nav2 cmd_vel -> faults -> cmd_vel_request -> supervisor -> robot/cmd_vel -> Flatland
LiDAR path:    Flatland robot/scan_raw -> faults -> robot/scan -> supervisor, Nav2
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from roverwatch_sim.launch_util import include


def generate_launch_description():
    share = FindPackageShare("roverwatch_sim")
    sim_time = {"use_sim_time": True}  # everything runs on Flatland's /clock
    return LaunchDescription(
        [
            DeclareLaunchArgument("supervisor", default_value="true", description="false = pass commands through"),
            DeclareLaunchArgument("fault", default_value="none", description="none|rogue|freeze|lidar_dropout"),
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
            Node(
                package="roverwatch_sim",
                executable="faults",
                parameters=[sim_time, {"fault": LaunchConfiguration("fault")}],
            ),
            Node(
                package="roverwatch_ros",
                executable="supervisor",
                output="screen",
                parameters=[sim_time, {"enabled": ParameterValue(LaunchConfiguration("supervisor"), value_type=bool)}],
            ),
        ]
    )
