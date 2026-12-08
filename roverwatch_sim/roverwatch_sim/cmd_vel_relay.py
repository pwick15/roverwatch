"""Forward Nav2's velocity commands to Flatland's robot.

Nav2 (Humble) publishes Twist on cmd_vel; Flatland's DiffDrive takes
TwistStamped on robot/cmd_vel. This node sits where the supervisor will go:
every command to the wheels passes through here. For now it passes all of them.
"""

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node


class CmdVelRelay(Node):
    def __init__(self):
        super().__init__("cmd_vel_relay")
        self.pub = self.create_publisher(TwistStamped, "robot/cmd_vel", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)

    def on_cmd(self, msg):
        out = TwistStamped(twist=msg)
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "base_link"
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(CmdVelRelay())
