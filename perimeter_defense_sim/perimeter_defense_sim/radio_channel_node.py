"""Simulated radio channel between the C2 and the UGVs (exercise tool).

Relays, for every robot:
  /fleet/heartbeat               -> /<robot>/radio/heartbeat   (C2 to robot)
  /<robot>/radio/transponder     -> /fleet/transponders        (robot to C2)
unless the robot is jammed. The jammed robots are set by the exercise
control on /sim/radio_jam (std_msgs/String, comma separated robot names,
empty string = nobody jammed), e.g.

  ros2 topic pub --once /sim/radio_jam std_msgs/String "{data: 'lup1'}"
  ros2 topic pub --once /sim/radio_jam std_msgs/String "{data: ''}"

The jamming state is published on /sim/radio_state (latched) for the umpire.
"""

from __future__ import annotations

from typing import Set

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header, String

from perimeter_defense_msgs.msg import Transponder


def parse_jam(text: str) -> Set[str]:
    return {r.strip() for r in text.replace(';', ',').split(',') if r.strip()}


class RadioChannelNode(Node):
    def __init__(self) -> None:
        super().__init__('radio_channel')
        self.declare_parameter('robots', ['lup1'])
        self.robots = [r for r in self.get_parameter('robots').value if r]
        self.jammed: Set[str] = set()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.state_pub = self.create_publisher(String, '/sim/radio_state', latched)
        # Volatile, so that 'ros2 topic pub' (volatile publisher) is compatible.
        self.create_subscription(String, '/sim/radio_jam', self.on_jam, 10)
        self.fix_pub = self.create_publisher(Transponder, '/fleet/transponders', 50)
        self.hb_pubs = {r: self.create_publisher(Header, f'/{r}/radio/heartbeat', 10) for r in self.robots}
        self.create_subscription(Header, '/fleet/heartbeat', self.on_heartbeat, 10)
        for r in self.robots:
            self.create_subscription(Transponder, f'/{r}/radio/transponder',
                                     lambda m, r=r: self.on_fix(r, m), 10)
        self.publish_state()

    def on_jam(self, msg: String) -> None:
        jammed = parse_jam(msg.data) & set(self.robots)
        if jammed != self.jammed:
            self.jammed = jammed
            self.get_logger().warn('jammed: ' + (', '.join(sorted(jammed)) or 'nobody'))
        self.publish_state()

    def publish_state(self) -> None:
        self.state_pub.publish(String(data=','.join(sorted(self.jammed))))

    def on_heartbeat(self, msg: Header) -> None:
        for r, pub in self.hb_pubs.items():
            if r not in self.jammed:
                pub.publish(msg)

    def on_fix(self, robot: str, msg: Transponder) -> None:
        if robot not in self.jammed:
            self.fix_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RadioChannelNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
