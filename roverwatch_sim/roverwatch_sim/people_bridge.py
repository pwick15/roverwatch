"""Mirror pedsim's people into Flatland, so the robot's LiDAR can see them.

pedsim decides where people walk; Flatland owns the physics and the LiDAR but
knows nothing about people. On every pedsim update this node:
  1. spawns a Flatland body for any person it hasn't seen yet,
  2. moves each body to that person's current position,
  3. publishes the people as markers, so Foxglove can draw them in replays.

The other direction (people reacting to the robot) needs no code here: pedsim
reads the robot's position from TF itself.
"""

import time

import rclpy
from flatland_msgs.srv import MoveModel, SpawnModel
from geometry_msgs.msg import Pose2D
from pedsim_msgs.msg import AgentStates
from rclpy.node import Node
from rclpy.duration import Duration
from visualization_msgs.msg import Marker, MarkerArray


# Re-request a spawn that hasn't been answered after this long (s). At startup
# Flatland can answer before it has discovered the bridge's reply channel, and
# DDS drops the reply: the person exists in Flatland but the bridge never hears
# so, and without a retry would never move them (an invisible person).
SPAWN_RETRY = 1.0


class PeopleBridge(Node):
    def __init__(self):
        super().__init__("people_bridge")
        self.person_model = self.declare_parameter("person_model", "").value
        if not self.person_model:
            raise ValueError("parameter 'person_model' (path to person.model.yaml) is required")

        self.spawn_client = self.create_client(SpawnModel, "spawn_model")
        self.move_client = self.create_client(MoveModel, "move_model")
        self.spawned = set()  # names Flatland has confirmed
        self.spawn_sent = {}  # name -> when a spawn was last requested, not yet confirmed

        self.marker_pub = self.create_publisher(MarkerArray, "people_markers", 10)
        self.create_subscription(AgentStates, "pedsim_simulator/simulated_agents", self.on_agents, 10)

    def on_agents(self, msg: AgentStates):
        if not (self.spawn_client.service_is_ready() and self.move_client.service_is_ready()):
            return  # Flatland still starting; pedsim sends the next update in 40 ms

        markers = MarkerArray()
        for agent in msg.agent_states:
            name = f"person_{agent.id}"
            pose = Pose2D(x=agent.pose.position.x, y=agent.pose.position.y)  # circle: heading irrelevant

            if name in self.spawned:
                # Fire and forget: at 25 Hz a lost move is corrected 40 ms later.
                self.move_client.call_async(MoveModel.Request(name=name, pose=pose))
            elif time.monotonic() - self.spawn_sent.get(name, float("-inf")) >= SPAWN_RETRY:
                self.spawn(name, pose)

            markers.markers.append(self.person_marker(agent, msg.header.frame_id))
        self.marker_pub.publish(markers)

    def spawn(self, name: str, pose: Pose2D):
        self.spawn_sent[name] = time.monotonic()
        request = SpawnModel.Request(yaml_path=self.person_model, name=name, ns=name, pose=pose)
        future = self.spawn_client.call_async(request)

        def done(f):
            result = f.result()
            # "already exists": an earlier request worked but its answer was lost.
            if result is not None and (result.success or "already exists" in result.message):
                self.spawned.add(name)
                self.spawn_sent.pop(name, None)
                self.get_logger().info(f"spawned {name}")
            else:
                self.spawn_sent.pop(name, None)  # retry on the next update
                self.get_logger().warn(f"spawning {name} failed: {result.message if result else f.exception()}")

        future.add_done_callback(done)

    def person_marker(self, agent, frame_id: str) -> Marker:
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "people"
        m.id = int(agent.id)
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose = agent.pose
        m.pose.position.z = 0.85  # cylinder origin is its centre: stand it on the floor
        m.scale.x = m.scale.y = 0.4  # same 0.2 m radius as person.model.yaml
        m.scale.z = 1.7
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.5, 0.0, 0.8
        m.lifetime = Duration(seconds=0.5).to_msg()  # vanishes if updates stop
        return m


def main():
    rclpy.init()
    node = PeopleBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
