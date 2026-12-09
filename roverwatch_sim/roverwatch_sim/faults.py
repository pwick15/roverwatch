"""Inject faults into the supervisor's inputs: the planner and the LiDAR, never
the supervisor itself (spec).

Sits on both input paths:
  Nav2 cmd_vel    --> [faults] --> cmd_vel_request --> supervisor
  robot/scan_raw  --> [faults] --> robot/scan      --> supervisor and Nav2
With no fault active it passes everything through unchanged (apart from fixing
Flatland's no-return convention, see on_scan).

Parameter `fault` picks the fault; it only applies while fault/active is true
(published by the scenario):
  none           nothing
  rogue          ignore Nav2 and drive at the nearest person at 1 m/s, twice the limit
  freeze         planner commands stop arriving (the robot keeps its last command)
  lidar_dropout  scans stop arriving (Nav2 and the supervisor both go blind)
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from pedsim_msgs.msg import AgentStates
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

FAULTS = ("none", "rogue", "freeze", "lidar_dropout")
ROGUE_SPEED = 1.0  # m/s, twice SR-03's limit: the rogue doesn't respect the robot spec
ROGUE_TURN = 2.0  # rad/s, likewise


class Faults(Node):
    def __init__(self):
        super().__init__("faults")
        self.fault = self.declare_parameter("fault", "none").value
        if self.fault not in FAULTS:
            raise ValueError(f"fault must be one of {FAULTS}, got {self.fault!r}")
        self.active = False
        self.robot = None  # (x, y, yaw), ground truth
        self.people = []  # [(x, y)]

        self.cmd_pub = self.create_publisher(Twist, "cmd_vel_request", 10)
        self.scan_pub = self.create_publisher(LaserScan, "robot/scan", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(LaserScan, "robot/scan_raw", self.on_scan, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "fault/active", self.on_active, latched)
        if self.fault == "rogue":
            self.create_subscription(Odometry, "robot/odometry/ground_truth", self.on_truth, 10)
            self.create_subscription(AgentStates, "pedsim_simulator/simulated_agents", self.on_people, 10)
            self.create_timer(0.05, self.rogue_tick)

    def on_active(self, msg):
        if msg.data != self.active:
            self.get_logger().info(f"fault {self.fault} {'ON' if msg.data else 'off'}")
        self.active = msg.data

    def on_cmd(self, msg):
        if self.active and self.fault in ("freeze", "rogue"):
            return  # frozen, or the rogue is driving instead
        self.cmd_pub.publish(msg)

    def on_scan(self, msg):
        if self.active and self.fault == "lidar_dropout":
            return
        # Flatland reports "nothing within range" as NaN. ROS convention (REP 117)
        # is +inf for that and NaN for a broken reading, which the supervisor
        # rightly treats as a sensor fault (SR-06). Fix the convention here,
        # before anything downstream sees the scan.
        msg.ranges = [math.inf if math.isnan(r) else r for r in msg.ranges]
        self.scan_pub.publish(msg)  # header stamp kept: a late scan still looks late

    def on_truth(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.robot = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_people(self, msg):
        self.people = [(a.pose.position.x, a.pose.position.y) for a in msg.agent_states]

    def rogue_tick(self):
        """Steer at the nearest person; full speed once roughly facing them."""
        if not (self.active and self.robot and self.people):
            return
        x, y, yaw = self.robot
        px, py = min(self.people, key=lambda p: math.dist(p, (x, y)))
        error = math.atan2(py - y, px - x) - yaw
        error = math.atan2(math.sin(error), math.cos(error))  # wrap to [-pi, pi]
        cmd = Twist()
        cmd.angular.z = max(-ROGUE_TURN, min(ROGUE_TURN, 3.0 * error))
        cmd.linear.x = ROGUE_SPEED if abs(error) < 0.6 else 0.2
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    try:
        rclpy.spin(Faults())
    except KeyboardInterrupt:
        pass  # launch shutdown
