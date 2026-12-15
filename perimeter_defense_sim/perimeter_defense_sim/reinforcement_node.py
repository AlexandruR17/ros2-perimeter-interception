"""The reinforcement team called in from outside the base (simulation side).

The base defends itself with what is inside it: two UGVs and the quick reaction
soldiers at their posts. This node adds what happens around that, once an
intruder is confirmed inside the fence:

  the siren          a state on /base/siren, a flashing marker over the base and
                     a line on the operator's board; a sound file only if one is
                     given in siren_sound, because a simulation machine often has
                     no audio at all and a missing speaker is not a failure
  the van            drives in from the west along the county road and up the
                     access road, and stops in front of the main gate at
                     van_arrival_s, the second it was asked to arrive at
  the team           team_size soldiers get out in a line behind the van and walk
                     in through the gate towards the detention building, where
                     the people the UGVs catch are taken
  the two scouts     one each way around the outside of the fence, to find the
                     breaches the intruders came through. A scout reports its
                     breach when it reaches it, one soldier of the team is sent
                     to hold that breach from the inside, and seal_s after he is
                     in place it counts as sealed
  the reports        an intruder the tracker sees outside the fence while the
                     scouts are searching is reported to the team, once in a
                     while, because that is what the scouts are out there for

It is off unless enabled is true. Two reasons, both deliberate: the measured
steps and the comparison of P3 are a controlled experiment on fixed scenarios,
and a sealed breach changes the scenario itself (the third intruder of mission 5
walks in 20 s after the alarm, through a breach that may be sealed by then); and
nothing here may change what the measured fleet does. So this node reads the
tracks and publishes only its own topics: no alert, no tasking, no transponder.

What is simulated and what is emulated: the van, the team and the scouts are
emulated, driven by the geometry in reinforcement.py, not by Nav2 and not by a
lidar. The soldiers of the team become real Gazebo actors in a later step; the
two scouts stay emulated on purpose, because two more Nav2 stacks on the same
machine would slow the simulation the measurements depend on. Inside the fence
the team walks in a straight line to its place and does not go round the
buildings: a planner there would be the same work as a third Nav2 stack, and
what is being shown is the timeline, not their pathfinding.
"""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from perimeter_defense_msgs.msg import Track, TrackArray
from perimeter_defense_sim.reinforcement import (ADVANCE, DISMOUNT, DONE, IDLE, INBOUND, Walker,
                                                 breach_outside, line_abreast, loop_coordinate,
                                                 loop_length, loop_point, outside_fence,
                                                 route_progress, route_speed, scout_search,
                                                 sealed_breaches)
from perimeter_defense_world.geometry import load_layout

XY = Tuple[float, float]


class Reinforcement(Node):
    PERIOD_S = 0.1

    def __init__(self) -> None:
        super().__init__('reinforcement')
        p = self.declare_parameter
        p('enabled', False)                # off unless a run asks for it
        p('van_arrival_s', 30.0)           # s from the alarm until the van stops at the gate
        p('team_size', 3)
        p('team_spacing', 1.2)             # m between two soldiers in the line
        p('team_speed', 1.4)               # m/s on foot
        p('scout_speed', 1.8)              # m/s, the scouting robots on the outside track
        p('scout_standoff', 1.0)           # m outside the fence
        p('guard_standoff', 1.5)           # m inside the fence, where a breach is held
        p('seal_s', 20.0)                  # s of holding a breach before it counts as sealed
        p('arrive_m', 0.6)                 # m, close enough to count as arrived
        p('siren_period_s', 1.0)           # s, the flash and the repeat of the sound
        p('siren_sound', '')               # path of a wav file, or empty for no sound
        p('report_period_s', 5.0)          # s between two reports about the same intruder
        p('reset_topic', '/saii4/rulare')  # a new run of the exercise is announced here: the team
                                           #   stands down and the breaches are open again
        self.enabled = bool(self.get_parameter('enabled').value)
        self.layout = load_layout()
        self.fmin, self.fmax = self.layout.fence_min, self.layout.fence_max
        self.standoff = float(self.get_parameter('scout_standoff').value)
        self.loop_n = loop_length(self.fmin, self.fmax, self.standoff)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.siren_pub = self.create_publisher(String, '/base/siren', latched)
        self.state_pub = self.create_publisher(String, '/reinforcement/state', 10)
        self.report_pub = self.create_publisher(String, '/reinforcement/reports', 10)
        self.sealed_pub = self.create_publisher(String, '/perimeter/sealed', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/reinforcement/markers', 10)
        self.create_subscription(TrackArray, '/threats/tracks', self.on_tracks, 10)
        # One exercise is several missions, one after another, and the base is put back as it was
        # between them. Without this the breaches sealed in one mission would still be sealed when
        # the next one starts, and its intruders would be stopped at the fence before anything
        # happened. Any message here means a new run: stand down and start over.
        if str(self.g('reset_topic')):
            self.create_subscription(String, str(self.g('reset_topic')),
                                     lambda _: self.reset(), 10)

        self.phase = IDLE
        self.t0: Optional[float] = None
        self.tracks: Dict[int, Track] = {}
        self.van = Walker('duba', self.van_route()[0], 0.0)
        self.team: List[Walker] = []
        self.scouts: List[Walker] = []
        self.scout_target: Dict[str, Optional[Tuple[str, float]]] = {}
        self.found: Dict[str, XY] = {}         # breach name -> where the scout reported it
        self.guard_at: Dict[str, XY] = {}      # breach name -> where the soldier holds it
        self.holder: Dict[str, str] = {}       # breach name -> name of that soldier
        self.held_since: Dict[str, float] = {}
        self.sealed: List[str] = []
        self.reported: Dict[int, float] = {}
        self.last = self.now_s()
        self.siren_pub.publish(String(data='off'))
        self.sealed_pub.publish(String(data='[]'))
        if self.enabled:
            self.create_timer(self.PERIOD_S, self.tick)
            self.get_logger().info('reinforcement team: waiting for the alarm')
        else:
            self.get_logger().info('reinforcement team: off (enabled:=false)')

    def g(self, name: str):
        return self.get_parameter(name).value

    def reset(self) -> None:
        """A new run starts: the team is back outside and the breaches are open again."""
        if self.t0 is not None:
            self.get_logger().warn('rulare noua: echipa de interventie se retrage, bresele se redeschid')
        self.phase = IDLE
        self.t0 = None
        self.tracks = {}
        self.van = Walker('duba', self.van_route()[0], 0.0)
        self.team, self.scouts = [], []
        self.scout_target, self.found, self.guard_at, self.holder = {}, {}, {}, {}
        self.held_since, self.reported = {}, {}
        self.sealed = []
        self.siren_pub.publish(String(data='off'))
        self.sealed_pub.publish(String(data='[]'))
        self.marker_pub.publish(MarkerArray(markers=[self.clear_markers()]))

    def clear_markers(self) -> Marker:
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.action = Marker.DELETEALL
        return m

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # -- the places it drives and walks to ------------------------------------
    def gate_x(self) -> float:
        gate = self.layout.surroundings.get('main_gate') or {}
        return (float(gate.get('from', 18.5)) + float(gate.get('to', 21.5))) / 2.0

    def gate_stop(self) -> XY:
        """Where the van stops: on the access road, in front of the closed gate."""
        return (self.gate_x(), self.fmin[1] - 2.0 * self.standoff)

    def van_route(self) -> List[XY]:
        """In from the west on the county road, then up the access road to the gate."""
        sur = self.layout.surroundings
        road_y = float((sur.get('county_road') or {}).get('y', -7.0))
        start_x = float((sur.get('bounds') or {}).get('min', [-40.0])[0]) / 2.0
        stop = self.gate_stop()
        return [(start_x, road_y), (stop[0], road_y), stop]

    def gate_in(self) -> List[XY]:
        """The two waypoints that take somebody on foot through the gate."""
        x = self.gate_x()
        return [(x, self.fmin[1] - 0.5), (x, self.fmin[1] + 1.5)]

    def guard_point(self, side: str, start: float, end: float) -> XY:
        """Where a soldier stands to hold a breach: inside the fence, facing out."""
        inside = -float(self.g('guard_standoff'))
        return breach_outside(side, start, end, self.fmin, self.fmax, inside)

    # -- the alarm ------------------------------------------------------------
    def on_tracks(self, msg: TrackArray) -> None:
        self.tracks = {int(t.id): t for t in msg.tracks}

    def intruder_inside(self) -> bool:
        return any(t.state == Track.STATE_TRACKED and t.classification == Track.CLASS_HOSTILE
                   and not outside_fence((t.position.x, t.position.y), self.fmin, self.fmax)
                   for t in self.tracks.values())

    def start(self, now: float) -> None:
        self.t0 = now
        self.phase = INBOUND
        self.van = Walker('duba', self.van_route()[0], 0.0)
        self.van.job = 'in drum spre poarta'
        self.siren_pub.publish(String(data='on'))
        self.play_siren()
        self.get_logger().warn('ALARMA: intrus confirmat in baza. Echipa de interventie a plecat.')

    def play_siren(self) -> None:
        """Best effort: a simulation machine usually has no sound, which is not an error."""
        path = str(self.g('siren_sound') or '')
        player = shutil.which('aplay') or shutil.which('paplay')
        if not path or not os.path.isfile(path) or player is None:
            return
        try:
            args = [player, '-q', path] if player.endswith('aplay') else [player, path]
            subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError:
            pass

    # -- the timeline ---------------------------------------------------------
    def tick(self) -> None:
        now = self.now_s()
        dt, self.last = max(0.0, now - self.last), now
        if self.t0 is None:
            if self.intruder_inside():
                self.start(now)
            else:
                return
        t = now - self.t0
        if self.phase == INBOUND:
            self.drive_van(t)
        else:
            for w in self.team:
                w.step(dt)
                if w.job == 'spre cladirea de arest' and w.arrived(float(self.g('arrive_m'))):
                    w.job = 'la cladirea de arest'
            for w in self.scouts:
                self.drive_scout(w, dt)
            self.check_scouts(now)
            self.check_seals(now)
        self.report_outside(now)
        self.publish(now, t)

    def drive_van(self, t: float) -> None:
        route = self.van_route()
        speed = route_speed(route, float(self.g('van_arrival_s')))
        self.van.position, self.van.heading = route_progress(route, speed * t)
        if t >= float(self.g('van_arrival_s')):
            self.dismount()

    def dismount(self) -> None:
        """The team gets out in a line behind the van; the two scouts leave at once."""
        stop = self.gate_stop()
        self.van.position, self.van.job = stop, 'oprita la poarta'
        count = max(1, int(self.g('team_size')))
        spacing = float(self.g('team_spacing'))
        places = line_abreast((stop[0], stop[1] - 1.5), math.pi / 2.0, count, spacing)
        entry = self.layout.detention.entry if self.layout.detention \
            else self.layout.objective_target
        posts = line_abreast(entry, math.pi / 2.0, count, spacing)
        self.team = []
        for i, (at, post) in enumerate(zip(places, posts)):
            w = Walker(f'INT-{i + 1}', at, float(self.g('team_speed')))
            w.send(self.gate_in() + [post])
            w.job = 'spre cladirea de arest'
            self.team.append(w)
        start_s = loop_coordinate(stop, self.fmin, self.fmax, self.standoff)
        coords = {br.name: loop_coordinate(
            breach_outside(br.side, br.start, br.end, self.fmin, self.fmax, self.standoff),
            self.fmin, self.fmax, self.standoff) for br in self.layout.breaches}
        self.scouts = []
        for name, anticlockwise in (('CRC-1', True), ('CRC-2', False)):
            w = Walker(name, stop, float(self.g('scout_speed')))
            w.job = 'cauta bresa'
            self.scouts.append(w)
            found = scout_search(start_s, list(coords.values()), self.loop_n, anticlockwise)
            if found is None:
                self.scout_target[name] = None
                continue
            target_s, _ = found
            which = min(coords, key=lambda n: abs(coords[n] - target_s))
            self.scout_target[name] = (which, target_s)
            w.send([loop_point(target_s, self.fmin, self.fmax, self.standoff)])
        self.phase = DISMOUNT
        self.get_logger().warn(f'Duba a oprit la poarta. {count} militari debarcati, '
                               f'doi roboti de cercetare cauta bresele.')

    def drive_scout(self, w: Walker, dt: float) -> None:
        """A scout keeps to the track around the outside of the fence, the way it set off."""
        target = self.scout_target.get(w.name)
        if target is None or not w.path:
            return
        _, target_s = target
        s_now = loop_coordinate(w.position, self.fmin, self.fmax, self.standoff)
        ahead, back = (target_s - s_now) % self.loop_n, (s_now - target_s) % self.loop_n
        if min(ahead, back) <= float(self.g('arrive_m')):
            w.position = w.path[0]
            return
        step = w.speed * dt * (1.0 if ahead <= back else -1.0)
        before = w.position
        w.position = loop_point(s_now + step, self.fmin, self.fmax, self.standoff)
        w.heading = math.atan2(w.position[1] - before[1], w.position[0] - before[0])

    def check_scouts(self, now: float) -> None:
        for w in self.scouts:
            target = self.scout_target.get(w.name)
            if target is None or w.goal is None:
                continue
            if math.dist(w.position, w.goal) > float(self.g('arrive_m')):
                continue
            name, _ = target
            if name in self.found:
                continue
            self.found[name] = w.goal
            w.job = f'bresa {name} gasita'
            self.report(f'{w.name}: bresa {name} gasita la '
                        f'({w.goal[0]:.1f}, {w.goal[1]:.1f})')
            self.send_holder(name)
        if self.phase == DISMOUNT and self.found:
            self.phase = ADVANCE

    def send_holder(self, breach: str) -> None:
        """The soldier of the team nearest the breach goes to hold it from the inside."""
        br = next((b for b in self.layout.breaches if b.name == breach), None)
        if br is None:
            return
        post = self.guard_point(br.side, br.start, br.end)
        self.guard_at[breach] = post
        free = [w for w in self.team if w.name not in self.holder.values()]
        if not free:
            self.report(f'bresa {breach} gasita, dar niciun militar liber')
            return
        who = min(free, key=lambda w: math.dist(w.position, post))
        self.holder[breach] = who.name
        inside = not outside_fence(who.position, self.fmin, self.fmax)
        who.send(([] if inside else self.gate_in()) + [post])
        who.job = f'spre bresa {breach}'

    def check_seals(self, now: float) -> None:
        for breach, soldier in self.holder.items():
            if breach in self.held_since:
                continue
            w = next((x for x in self.team if x.name == soldier), None)
            if w is None or math.dist(w.position, self.guard_at[breach]) > float(self.g('arrive_m')):
                continue
            self.held_since[breach] = now
            w.job = f'pazeste bresa {breach}'
            self.report(f'{w.name}: in pozitie la bresa {breach}, incepe fixarea')
        done = sealed_breaches(self.held_since, now, float(self.g('seal_s')))
        if done == self.sealed:
            return
        for breach in done:
            if breach in self.sealed:
                continue
            self.report(f'bresa {breach} fixata: nu mai trece nimeni prin ea')
            w = next((x for x in self.team if x.name == self.holder.get(breach)), None)
            if w is not None:
                w.job = f'bresa {breach} fixata'
        self.sealed = done
        self.sealed_pub.publish(String(data=json.dumps(done)))
        if self.found and len(done) == len(self.found):
            self.phase = DONE

    def report_outside(self, now: float) -> None:
        """An intruder seen outside the fence is reported to the team, once in a while.

        Only while the scouts are out: that is what they are out there for, and once
        every breach found is sealed they are no longer searching.
        """
        if self.phase in (IDLE, INBOUND, DONE):
            return
        period = float(self.g('report_period_s'))
        for i, t in sorted(self.tracks.items()):
            if t.state != Track.STATE_TRACKED or t.classification == Track.CLASS_FRIEND:
                continue
            p = (t.position.x, t.position.y)
            if not outside_fence(p, self.fmin, self.fmax):
                continue
            if now - self.reported.get(i, -math.inf) < period:
                continue
            self.reported[i] = now
            self.report(f'intrus in afara gardului, T{i} la ({p[0]:.1f}, {p[1]:.1f})')

    def report(self, text: str) -> None:
        self.report_pub.publish(String(data=text))
        self.get_logger().warn(f'INTERVENTIE: {text}')

    # -- what the operator sees -----------------------------------------------
    def publish(self, now: float, t: float) -> None:
        self.state_pub.publish(String(data=json.dumps({
            'faza': self.phase, 't_s': round(t, 1),
            'duba': [round(self.van.position[0], 2), round(self.van.position[1], 2)],
            'militari': {w.name: [round(w.position[0], 2), round(w.position[1], 2), w.job]
                         for w in self.team},
            'cercetasi': {w.name: [round(w.position[0], 2), round(w.position[1], 2), w.job]
                          for w in self.scouts},
            'brese_gasite': sorted(self.found), 'brese_fixate': list(self.sealed),
        })))
        self.marker_pub.publish(MarkerArray(markers=self.markers(now)))

    def markers(self, now: float) -> List[Marker]:
        period = float(self.g('siren_period_s'))
        flash = (now % (2.0 * period)) < period
        out = [self.box('siren', 0, (self.layout.objective_target[0],
                                     self.layout.objective_target[1], 7.0), (1.6, 1.6, 1.6),
                        (1.0, 0.1, 0.1, 0.95 if flash else 0.15)),
               self.box('van', 0, (self.van.position[0], self.van.position[1], 1.0),
                        (4.6, 2.1, 2.0), (0.25, 0.3, 0.22, 1.0))]
        for k, w in enumerate(self.team):
            out.append(self.box('team', k, (w.position[0], w.position[1], 0.9),
                                (0.5, 0.5, 1.8), (0.45, 0.75, 1.0, 1.0)))
            out.append(self.label('team_text', k, (w.position[0], w.position[1], 2.3),
                                  f'{w.name} {w.job}'))
        for k, w in enumerate(self.scouts):
            out.append(self.box('scout', k, (w.position[0], w.position[1], 0.4),
                                (0.9, 0.7, 0.6), (1.0, 0.85, 0.2, 1.0)))
            out.append(self.label('scout_text', k, (w.position[0], w.position[1], 1.4),
                                  f'{w.name} {w.job}'))
        for k, (name, p) in enumerate(sorted(self.found.items())):
            done = name in self.sealed
            out.append(self.label('breach_text', k, (p[0], p[1], 2.6),
                                  f'BRESA {name.upper()}: ' + ('FIXATA' if done else 'GASITA')))
        return out

    def marker(self, ns: str, i: int, kind: int) -> Marker:
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, i, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def box(self, ns: str, i: int, at: Tuple[float, float, float],
            size: Tuple[float, float, float], rgba: Tuple[float, float, float, float]) -> Marker:
        m = self.marker(ns, i, Marker.CUBE)
        m.pose.position = Point(x=at[0], y=at[1], z=at[2])
        m.scale.x, m.scale.y, m.scale.z = size
        m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
        return m

    def label(self, ns: str, i: int, at: Tuple[float, float, float], text: str) -> Marker:
        m = self.marker(ns, i, Marker.TEXT_VIEW_FACING)
        m.pose.position = Point(x=at[0], y=at[1], z=at[2])
        m.scale.z = 0.5
        m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        m.text = text
        return m


def main() -> None:
    rclpy.init()
    node = Reinforcement()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
