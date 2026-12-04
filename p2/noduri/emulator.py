#!/usr/bin/env python3
"""SAII4.0 P2 - emulator: a scripted intruder and its (emulated) detection.

What does not come from the simulation in this step: the person and the
perception chain that sees him (fence sensor + lidar person detector).
Following the review of P1 ("detection and identification may be emulated"),
this node replaces both:

  * a scripted intruder enters through the north breach of FOB-3 and walks
    the west route to the ammunition depot entrance (A* path on the base
    layout, 1.3 m/s), starting again at the beginning of every run
    (/saii4/rulare);
  * his position is published as person detections on /perimeter/detections
    (perimeter_defense_msgs/DetectionArray, map frame, 10 Hz, 0.10 m noise),
    the same interface the lidar person detector feeds. Tracking (Kalman),
    IFF and the role allocation are the real nodes of the project;
  * his reaction to the UGV warning is scripted as in P1 (on_warning stop):
    he stops when a ROBOT_WARNING alert is issued within 3 m of him by a UGV
    that is within 5 m (/fleet/alerts);
  * he is a body: he does not walk through a UGV standing in his way (waits while a
    UGV is within 0.9 m ahead of him). He is not in Gazebo, so the lidar and the Nav2
    costmaps do not see him (an obstacle source in the costmaps was tried: it made Nav2
    abort the goals next to him and the roles swap, see CITESTE.md);
  * once the track is neutralized (/threats/neutralize: the hand-over to the
    personnel, step 7, emulated between runs) he is taken away: no detections.

Injected failure (scenario "esec", P1 failure scenario "intruder lost from
tracking"): after ESEC_DUPA_S, or earlier when a UGV gets within 7 m of him
(after 3 s of walking), he hides behind the buildings (west of the workshop,
next to the hangar) and stays there: no more detections.

Evaluation only (never used by the decision nodes): the true position on
/sim/emulated/intruder_pose (PoseStamped) and the script state on
/sim/emulated/intruder_state (String), plus an RViz marker on /sim/truth_markers.
"""
import math
import random

from geometry_msgs.msg import Pose, PoseStamped
from std_msgs.msg import String, UInt32
from visualization_msgs.msg import Marker, MarkerArray

from perimeter_defense_msgs.msg import Alert, Detection, DetectionArray
from perimeter_defense_sim.path_planning import GridPlanner, plan_route
from perimeter_defense_world.geometry import load_layout
from saii4 import EmulatorBaza, ruleaza

VISIBLE = ('walking', 'stopped', 'at_objective')


class Emulator(EmulatorBaza):
    NUME = 'emulator_intrus'
    PERIOADA_S = 0.1           # 10 Hz, as the lidar person detector

    def configureaza(self):
        p = self.declare_parameter
        p('robots', ['lup2', 'lup3'])
        p('route', 'west')                 # west or east, from the north breach
        p('start_delay', 1.0)              # s after the start of the run
        p('walk_speed', 1.3)               # m/s
        p('noise', 0.10)                   # m, one sigma, emulated detection error
        p('target_radius', 0.9)            # m, he stops at the depot entrance
        p('warn_radius', 3.0)              # m, the warning must be issued this close to him
        p('robot_radius', 5.0)             # m, the warning UGV must be this close
        p('hide_robot_m', 7.0)             # m, failure run: he hides when a UGV gets this close
        p('hide_after_s', 3.0)             # ... but only after walking this long (target hostile, engaged)
        self.esec_run = False
        g = lambda n: self.get_parameter(n).value   # noqa: E731
        self.robots = list(g('robots'))
        layout = load_layout()
        self.target = layout.objective_target
        self.fence_min, self.fence_max = layout.fence_min, layout.fence_max
        spawn = layout.intruder_spawns['north_breach']
        br = layout.breach_by_name('north')
        inside = (br.center(layout.fence_min, layout.fence_max)[0], layout.fence_max[1] - 2.0)
        via = layout.intruder_spawns['north_route_west' if g('route') == 'west' else 'north_route_east']
        self.path = plan_route(GridPlanner(layout), [spawn, inside, via, self.target])
        self.length = sum(math.dist(a, b) for a, b in zip(self.path, self.path[1:]))
        self.speed = float(g('walk_speed'))
        self.noise = float(g('noise'))
        self.rng = random.Random(3)

        self.state = 'idle'
        self.s = 0.0                       # m walked along the path
        self.pos = self.path[0]
        self.t_start = None
        self.t_last = None
        self.robot_pos = {}

        self.det_pub = self.create_publisher(DetectionArray, '/perimeter/detections', 10)
        self.truth_pub = self.create_publisher(PoseStamped, '/sim/emulated/intruder_pose', 10)
        self.state_pub = self.create_publisher(String, '/sim/emulated/intruder_state', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/sim/truth_markers', 10)
        for r in self.robots:
            self.create_subscription(Pose, f'/sim/ground_truth/{r}/pose',
                                     lambda m, r=r: self.robot_pos.__setitem__(r, (m.position.x, m.position.y)), 10)
        self.create_subscription(Alert, '/fleet/alerts', self.on_alert, 10)
        self.create_subscription(UInt32, '/threats/neutralize', self.on_neutralize, 10)
        self.get_logger().info(f'scripted intruder: north breach -> depot, {self.length:.1f} m '
                               f'at {self.speed} m/s (emulated detection, {self.noise} m noise)')

    # -- run control --------------------------------------------------------
    def _cb_rulare(self, msg):
        super()._cb_rulare(msg)            # failure timer of the kit
        self.esec_run = self._t_esec is not None
        self.state, self.s, self.pos = 'waiting', 0.0, self.path[0]
        self.t_start = self.now() + float(self.get_parameter('start_delay').value)
        self.t_last = None
        self.get_logger().info('new run: intruder at the north breach')

    def on_neutralize(self, _msg):
        if self.state in VISIBLE:
            self.set_state('removed')      # taken over by the personnel

    def on_alert(self, msg):
        """Loudspeaker warning of a UGV: he stops (P1, on_warning stop)."""
        if msg.type != Alert.TYPE_ROBOT_WARNING or self.state != 'walking':
            return
        if math.dist(self.pos, (msg.position.x, msg.position.y)) > self.get_parameter('warn_radius').value:
            return
        robot = msg.source.split('/')[-1].replace('-', '').lower()      # ugv/LUP-2 -> lup2
        p = self.robot_pos.get(robot)
        if p is not None and math.dist(p, self.pos) <= self.get_parameter('robot_radius').value:
            self.set_state('stopped')

    # -- periodic -----------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state):
        if state != self.state:
            self.get_logger().warn(f'intruder: {self.state} -> {state} at ({self.pos[0]:.1f}, {self.pos[1]:.1f})')
            self.state = state

    def publica(self):
        now = self.now()
        if self.in_esec and self.state in VISIBLE:
            self.set_state('hidden')       # behind the buildings: no sensor sees him
        elif self.esec_run and self.state == 'walking' and self.t_start is not None and \
                now - self.t_start >= self.get_parameter('hide_after_s').value and \
                self.nearest_robot() <= self.get_parameter('hide_robot_m').value:
            # A UGV close to him interrupts the failure: a UGV patrolling near the breach
            # reaches him before ESEC_DUPA_S. He sees it coming and hides at once.
            self.get_logger().warn('ESEC INJECTAT (UGV approaching)')
            self.set_state('hidden')
        if self.state == 'waiting' and now >= self.t_start:
            self.set_state('walking')
            self.t_last = now
        if self.state == 'walking' and not self.blocked():
            self.s = min(self.length, self.s + self.speed * max(0.0, now - self.t_last))
            self.pos = self.point_at(self.s)
            if math.dist(self.pos, self.target) <= self.get_parameter('target_radius').value:
                self.set_state('at_objective')
        self.t_last = now
        stamp = self.get_clock().now().to_msg()
        if self.state in VISIBLE:
            self.publish_detection(stamp)
        if self.state != 'idle':
            truth = PoseStamped()
            truth.header.stamp, truth.header.frame_id = stamp, 'map'
            truth.pose.position.x, truth.pose.position.y = self.pos
            self.truth_pub.publish(truth)
        self.state_pub.publish(String(data=self.state))
        self.publish_marker(stamp)

    def nearest_robot(self):
        return min((math.dist(p, self.pos) for p in self.robot_pos.values()), default=math.inf)

    def blocked(self):
        """A UGV stands within 0.9 m ahead of him: he cannot walk through it."""
        nxt = self.point_at(self.s + 0.5)
        hx, hy = nxt[0] - self.pos[0], nxt[1] - self.pos[1]
        for p in self.robot_pos.values():
            dx, dy = p[0] - self.pos[0], p[1] - self.pos[1]
            if math.hypot(dx, dy) < 0.9 and dx * hx + dy * hy > 0.0:
                return True
        return False

    def point_at(self, s):
        for a, b in zip(self.path, self.path[1:]):
            d = math.dist(a, b)
            if s <= d and d > 0:
                return (a[0] + (b[0] - a[0]) * s / d, a[1] + (b[1] - a[1]) * s / d)
            s -= d
        return self.path[-1]

    def publish_detection(self, stamp):
        out = DetectionArray()
        out.header.stamp, out.header.frame_id = stamp, 'map'
        d = Detection()
        d.position.x = self.pos[0] + self.rng.gauss(0.0, self.noise)
        d.position.y = self.pos[1] + self.rng.gauss(0.0, self.noise)
        d.width, d.points, d.source = 0.5, 12, 'emulated'
        d.range = min((math.dist(p, self.pos) for p in self.robot_pos.values()), default=0.0)
        out.detections.append(d)
        self.det_pub.publish(out)

    def publish_marker(self, stamp):
        body, label = Marker(), Marker()
        for m, i in ((body, 0), (label, 1)):
            m.header.stamp, m.header.frame_id = stamp, 'map'
            m.ns, m.id = 'emulated_intruder', i
            m.action = Marker.ADD if self.state not in ('idle', 'removed') else Marker.DELETE
            m.pose.position.x, m.pose.position.y = self.pos
            m.pose.orientation.w = 1.0
        body.type = Marker.CYLINDER
        body.pose.position.z = 0.9
        body.scale.x = body.scale.y = 0.5
        body.scale.z = 1.8
        hidden = self.state == 'hidden'
        rgba = (0.5, 0.5, 0.5, 0.5) if hidden else (0.9, 0.1, 0.1, 0.8)
        body.color.r, body.color.g, body.color.b, body.color.a = rgba
        label.type = Marker.TEXT_VIEW_FACING
        label.pose.position.z = 2.3
        label.scale.z = 0.5
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = f'INTRUDER (emulated): {self.state}'
        self.marker_pub.publish(MarkerArray(markers=[body, label]))


if __name__ == '__main__':
    ruleaza(Emulator)
