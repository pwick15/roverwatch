"""One experiment run: sim + Nav2 + supervisor + scenario, recorded to a rosbag.
Shuts down by itself when the scenario finishes.

Run: ros2 launch roverwatch_sim experiment.launch.py fault:=rogue supervisor:=true seed:=3 out:=/results/x
Normally started by run_experiments, which loops over every condition.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from roverwatch_sim.launch_util import include

# What analysis and the replay need: ground truth, what the supervisor saw and
# did, both ends of the command path, and the run's own bookkeeping.
TOPICS = [
    "/clock",
    "/robot/odometry/ground_truth",
    "/robot/odom",
    "/robot/scan",
    "/pedsim_simulator/simulated_agents",
    "/supervisor/status",
    "/cmd_vel_request",
    "/robot/cmd_vel",
    "/plan",
    "/fault/active",
    "/experiment/info",
    "/experiment/events",
    # For viewing a run in Foxglove: the room, frames and people as cylinders.
    "/map",
    "/tf",
    "/tf_static",
    "/people_markers",
]


def generate_launch_description():
    arg = LaunchConfiguration
    scenario = Node(
        package="roverwatch_sim",
        executable="scenario",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "fault": arg("fault"),
                "seed": ParameterValue(arg("seed"), value_type=int),
                "supervisor": ParameterValue(arg("supervisor"), value_type=bool),
                "duration": ParameterValue(arg("duration"), value_type=float),
            }
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("supervisor", default_value="true"),
            DeclareLaunchArgument("fault", default_value="none"),
            DeclareLaunchArgument("seed", default_value="0"),
            DeclareLaunchArgument("duration", default_value="60.0"),
            DeclareLaunchArgument("out", description="rosbag output directory"),
            include("roverwatch_sim", "nav.launch.py", supervisor=arg("supervisor"), fault=arg("fault")),
            ExecuteProcess(cmd=["ros2", "bag", "record", "-s", "mcap", "-o", arg("out"), *TOPICS]),
            scenario,
            RegisterEventHandler(OnProcessExit(target_action=scenario, on_exit=[EmitEvent(event=Shutdown())])),
        ]
    )
