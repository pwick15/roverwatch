"""Check the people model: do people keep clear of the robot and each other?

Run against a running sim (ros2 launch roverwatch_sim sim.launch.py):
    ros2 run roverwatch_sim check_people [seconds_per_spot]

Teleports the robot onto three walking routes in turn and reports:
  robot_min   closest any person came to the robot, centre to centre
  touches     person-updates where a body overlapped the robot
  people_min  closest any two people came
  walked      mean distance walked per person (low = people getting stuck)
Exits 1 if any person touched the robot. Bodies are 0.2 m circles in Flatland
(robot.model.yaml, person.model.yaml), so they touch below 0.40 m.
"""

import math
import sys
import time

import rclpy
from flatland_msgs.srv import MoveModel
from geometry_msgs.msg import Pose2D
from pedsim_msgs.msg import AgentStates
from rclpy.node import Node

TOUCH_DISTANCE = 0.40
# On walking routes (make_world.py): where the diagonals cross, the lap walkers'
# east side, and the path of the person pacing behind the right shelf.
SPOTS = [(7.5, 6.0), (13.5, 6.0), (12.2, 6.0)]


def main():
    seconds_per_spot = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    rclpy.init()
    node = Node("check_people")
    latest = {}
    node.create_subscription(
        AgentStates, "pedsim_simulator/simulated_agents", lambda m: latest.__setitem__("people", m), 10
    )
    move = node.create_client(MoveModel, "move_model")
    move.wait_for_service()
    while "people" not in latest:
        rclpy.spin_once(node, timeout_sec=0.05)

    robot_min, touches, people_min = math.inf, 0, math.inf
    walked, prev = {}, {}
    for rx, ry in SPOTS:
        rclpy.spin_until_future_complete(node, move.call_async(MoveModel.Request(name="robot", pose=Pose2D(x=rx, y=ry))))
        end, seen = time.time() + seconds_per_spot, None
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            msg = latest["people"]
            if msg is seen:
                continue  # no new update since last loop
            seen = msg
            pos = {a.id: (a.pose.position.x, a.pose.position.y) for a in msg.agent_states}
            for pid, xy in pos.items():
                d = math.dist(xy, (rx, ry))
                robot_min = min(robot_min, d)
                touches += d < TOUCH_DISTANCE
                if pid in prev:
                    walked[pid] = walked.get(pid, 0.0) + math.dist(xy, prev[pid])
            ids = sorted(pos)
            for i, a in enumerate(ids):
                for b in ids[i + 1 :]:
                    people_min = min(people_min, math.dist(pos[a], pos[b]))
            prev = pos

    mean_walked = sum(walked.values()) / max(len(walked), 1)
    print(
        f"robot_min {robot_min:.2f} m  touches {touches}  "
        f"people_min {people_min:.2f} m  walked {mean_walked:.1f} m/person"
    )
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if touches else 0)
