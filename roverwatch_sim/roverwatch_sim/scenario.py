"""Conduct one experiment run, then exit (experiment.launch.py then shuts down).

  1. wait for Nav2, then put the robot at a random start (from `seed`)
  2. wait a random 0-8 s, so people are somewhere different each run
  3. for `duration` seconds: send random goals one after another, and switch
     the fault on and off on schedule (fault/active, read by the faults node)

Publishes experiment/info once (what this run is, and when it started) and
experiment/events (each goal sent or finished), both as JSON, for analysis.
All timing is on the simulator's clock.
"""

import json
import math
import random

import rclpy
from action_msgs.msg import GoalStatus
from flatland_msgs.srv import MoveModel
from geometry_msgs.msg import Pose2D
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

# Starts and goals are drawn from these free spots. Each is at least ~1 m from
# every pedsim waypoint (make_world.py): a robot parked on a waypoint stops
# people reaching it, so they circle the robot and it never gets moving.
SPOTS = [(3.0, 3.5), (4.0, 10.0), (7.5, 5.0), (12.5, 6.0), (10.0, 2.0), (2.5, 7.5), (5.0, 6.5), (10.5, 10.8)]


class Scenario(Node):
    def __init__(self):
        super().__init__("scenario")
        self.fault = self.declare_parameter("fault", "none").value
        self.seed = self.declare_parameter("seed", 0).value
        self.supervisor = self.declare_parameter("supervisor", True).value  # recorded only
        self.duration = self.declare_parameter("duration", 60.0).value
        self.fault_start = self.declare_parameter("fault_start", 20.0).value
        self.fault_duration = self.declare_parameter("fault_duration", 5.0).value
        self.rng = random.Random(self.seed)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.fault_pub = self.create_publisher(Bool, "fault/active", latched)
        self.info_pub = self.create_publisher(String, "experiment/info", latched)
        self.event_pub = self.create_publisher(String, "experiment/events", 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.move = self.create_client(MoveModel, "move_model")

        self.state = "waiting"
        self.t0 = None
        self.go_at = None
        self.goal = None  # spot index being driven to
        self.goal_handle = None
        self.goal_pending = False
        self.fault_on = None
        self.reached = 0
        self.done = False
        self.publish_fault(False)
        self.create_timer(0.1, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, **fields):
        self.event_pub.publish(String(data=json.dumps({"t": self.now() - self.t0, **fields})))

    def publish_fault(self, on):
        if on != self.fault_on:
            self.fault_on = on
            self.fault_pub.publish(Bool(data=on))
            if self.t0 is not None:
                self.event(fault=self.fault, active=on)

    def tick(self):
        if self.state == "waiting":
            if self.nav.server_is_ready() and self.move.service_is_ready():
                self.start = self.rng.choice(range(len(SPOTS)))
                x, y = SPOTS[self.start]
                yaw = self.rng.uniform(-math.pi, math.pi)
                self.move.call_async(MoveModel.Request(name="robot", pose=Pose2D(x=x, y=y, theta=yaw)))
                self.goal = self.start
                self.go_at = self.now() + 1.0 + self.rng.uniform(0.0, 8.0)
                self.state = "settling"
        elif self.state == "settling":
            if self.now() >= self.go_at:
                self.t0 = self.now()
                info = {"fault": self.fault, "seed": self.seed, "supervisor": self.supervisor,
                        "duration": self.duration, "t0": self.t0, "start": SPOTS[self.start]}
                self.info_pub.publish(String(data=json.dumps(info)))
                self.get_logger().info(f"running: {info}")
                self.state = "running"
        elif self.state == "running":
            self.run_tick()

    def run_tick(self):
        elapsed = self.now() - self.t0
        if elapsed >= self.duration:
            self.finish()
            return
        if self.fault == "rogue":
            self.publish_fault(elapsed >= 2.0)
        elif self.fault in ("freeze", "lidar_dropout"):
            self.publish_fault(self.fault_start <= elapsed < self.fault_start + self.fault_duration)
        if self.goal_handle is None and not self.goal_pending:
            self.send_goal()

    def send_goal(self):
        self.goal = self.rng.choice([i for i in range(len(SPOTS)) if i != self.goal])
        x, y = SPOTS[self.goal]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.w = 1.0
        self.goal_pending = True
        self.event(goal=[x, y], status="sent")
        self.nav.send_goal_async(goal).add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        self.goal_pending = False
        handle = future.result()
        if not handle.accepted:
            self.event(goal=SPOTS[self.goal], status="rejected")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        status = future.result().status
        succeeded = status == GoalStatus.STATUS_SUCCEEDED
        self.reached += succeeded
        if not self.done:
            self.event(goal=SPOTS[self.goal], status="succeeded" if succeeded else f"failed({status})")
        self.goal_handle = None

    def finish(self):
        self.done = True
        self.publish_fault(False)
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.event(status="done", goals_reached=self.reached)
        self.get_logger().info(f"done: {self.reached} goals reached")
        self.state = "finished"
        raise SystemExit  # ends spin(); the launch file shuts the rest down


def main():
    rclpy.init()
    node = Scenario()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
