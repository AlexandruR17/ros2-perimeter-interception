"""Link monitor on board a UGV: safe state when the radio link to the C2 is lost.

Listens to the C2 heartbeat as received over the radio (radio/heartbeat,
relayed by the simulated radio channel). Without a heartbeat for link_lost
seconds the robot stops what it was doing and enters its safe state: patrol
paused, speed capped at safe_speed, drive to the nearest point of its patrol
route and wait there. Once heartbeats have come for link_restore seconds
(hysteresis, core/contain.LinkMonitor) the speed cap is lifted and the
patrol resumes; the C2 allocator gives the robot a new role from there.

The robot never engages anybody on its own in the safe state.
"""

from __future__ import annotations

import math
from typing import List, Tuple

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, Header
from tf2_ros import Buffer, TransformListener

from perimeter_defense.core.contain import LinkMonitor
from perimeter_defense.ros_utils import lookup_pose2d, spin_node
from perimeter_defense_world.geometry import load_layout

XY = Tuple[float, float]


def nearest_point(points: List[XY], p: XY) -> XY:
    return min(points, key=lambda q: math.dist(q, p))


class LinkMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__('link_monitor')
        self.declare_parameter('robot', 'lup1')
        self.declare_parameter('route_name', '')            # default: the robot name
        self.declare_parameter('zones_file', '')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('link_lost', 3.0)            # s without heartbeat
        self.declare_parameter('link_restore', 5.0)         # s of heartbeats before resuming
        self.declare_parameter('safe_speed', 0.5)           # m/s in the safe state
        self.declare_parameter('period', 0.5)
        self.robot: str = self.get_parameter('robot').value
        route = self.get_parameter('route_name').value or self.robot
        layout = load_layout(self.get_parameter('zones_file').value or None)
        self.route: List[XY] = [tuple(p) for p in layout.patrol_routes[route]]
        self.frame: str = self.get_parameter('global_frame').value
        self.safe_speed = float(self.get_parameter('safe_speed').value)
        self.link = LinkMonitor(float(self.get_parameter('link_lost').value),
                                float(self.get_parameter('link_restore').value))
        self.safe = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.patrol_pub = self.create_publisher(Bool, 'patrol_enable', 10)
        self.speed_pub = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.create_subscription(Header, 'radio/heartbeat', lambda _m: self.link.on_fix(self.now_s()), 10)
        self.create_timer(float(self.get_parameter('period').value), self.tick)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self) -> None:
        lost = self.link.update(self.now_s())
        if lost and not self.safe:
            self.enter_safe_state()
        elif not lost and self.safe:
            self.safe = False
            self.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=0.0))
            self.patrol_pub.publish(Bool(data=True))
            self.get_logger().warn('radio link restored: patrol resumed')
        elif self.safe:
            self.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=self.safe_speed))

    def enter_safe_state(self) -> None:
        self.safe = True
        self.patrol_pub.publish(Bool(data=False))
        self.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=self.safe_speed))
        pose = lookup_pose2d(self.tf_buffer, self.frame, f'{self.robot}/base_link')
        if pose is None or not self.client.server_is_ready():
            self.get_logger().error('radio link LOST: stopped (no pose or no navigator)')
            return
        x, y = nearest_point(self.route, pose[:2])
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        yaw = pose[2]
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        # A new goal preempts the one the C2 had given (Nav2 accepts the latest goal).
        self.client.send_goal_async(goal)
        self.get_logger().error(f'radio link LOST: safe state, {self.safe_speed} m/s to the nearest '
                                f'patrol point ({x:.1f}, {y:.1f}), waiting there')


def main(args=None) -> None:
    spin_node(LinkMonitorNode, args)


if __name__ == '__main__':
    main()
