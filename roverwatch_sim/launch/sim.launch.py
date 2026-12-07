"""Start the simulation: Flatland (room, robot, LiDAR), pedsim (people), and
the bridge that puts pedsim's people into Flatland.

Run: ros2 launch roverwatch_sim sim.launch.py
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, **args):
    """Include another package's launch file, passing launch arguments."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", launch_file])),
        launch_arguments=args.items(),
    )


def generate_launch_description():
    share = FindPackageShare("roverwatch_sim")
    room = PathJoinSubstitution([share, "worlds", "room"])
    return LaunchDescription(
        [
            include("flatland_server", "server.launch.py", world_path=PathJoinSubstitution([room, "world.yaml"])),
            include(
                "pedsim_simulator",
                "simulator_launch.py",
                scene_file=PathJoinSubstitution([room, "scene.xml"]),
                config_file=PathJoinSubstitution([share, "config", "pedsim.yaml"]),
            ),
            Node(
                package="roverwatch_sim",
                executable="people_bridge",
                output="screen",
                parameters=[{"person_model": PathJoinSubstitution([room, "person.model.yaml"])}],
            ),
        ]
    )
