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
from geometry_msgs.msg import Point, Pose, Twist, Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from perimeter_defense_msgs.msg import Custody, Track, TrackArray
from perimeter_defense_sim.reinforcement import (ADVANCE, DISMOUNT, DONE, IDLE, INBOUND, Walker,
                                                 breach_outside, dismount_places, gate_stop,
                                                 chase, drive_to, entity, line_abreast,
                                                 loop_coordinate,
                                                 loop_length, loop_point, outside_fence,
                                                 route_progress, route_speed, scout_search,
                                                 sealed_breaches, van_park)
from perimeter_defense_world.geometry import load_layout

# Where the alarm band sits: metres above the top of the map, over the title of the
# board, so that it never covers the base. The labels of the bodies are moved this far
# aside, and the breach labels this far inside the fence, so they can all be read.
BAND_OVER_MAP = 4.2
LABEL_OFFSET = 1.1
BREACH_LABEL_IN = 2.4
PHASE_TEXT = {INBOUND: 'ECHIPA IN DEPLASARE', DISMOUNT: 'ECHIPA LA POARTA',
              ADVANCE: 'ECHIPA IN DISPOZITIV', DONE: 'BRESE FIXATE'}

XY = Tuple[float, float]


def xy_of(p: Pose) -> XY:
    return (p.position.x, p.position.y)


def pose_of(p: Pose) -> Tuple[float, float, float]:
    """(x, y, yaw) of a pose, the yaw straight out of the quaternion."""
    q = p.orientation
    return (p.position.x, p.position.y,
            math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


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
        p('siren_audio', True)             # play the alarm out loud as well
        p('siren_sound', '')               # a wav file of your own; empty means the one in the
                                           #   package, sounds/siren.wav, written by make_siren.py
        p('gazebo', True)                  # drive the bodies in the world as well as the markers
        p('convoy_spacing', 2.6)           # m between the van and a scout on the road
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
        # Who is already locked up: a person in the detention building is not a
        # reason to keep the siren on, and the alarm has to be able to end.
        self.create_subscription(Custody, '/perimeter/custody', self.on_custody, 10)
        # The bodies in Gazebo: three soldiers as animated actors and three vehicles on
        # wheels. The node stays the one that decides where everybody is; these follow it
        # (chase and drive_to), so the geometry and the markers never depend on the physics.
        self.names = [entity(f'INT-{i + 1}') for i in range(max(1, int(self.g('team_size'))))]
        self.cars = [entity(n) for n in ('duba', 'CRC-1', 'CRC-2')]
        self.actor_cmd, self.car_cmd = {}, {}
        self.actor_pose, self.car_pose = {}, {}
        for n in self.names:
            self.actor_cmd[n] = self.create_publisher(Vector3, f'/actor/{n}/cmd_vel', 10)
            self.create_subscription(Pose, f'/sim/actors/{n}/pose',
                                     lambda m, n=n: self.actor_pose.__setitem__(n, xy_of(m)), 10)
        for n in self.cars:
            self.car_cmd[n] = self.create_publisher(Twist, f'/model/{n}/cmd_vel', 10)
            self.create_subscription(Pose, f'/model/{n}/pose',
                                     lambda m, n=n: self.car_pose.__setitem__(n, pose_of(m)), 10)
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
        self.custody: Dict[int, int] = {}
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
        self.siren_on = False
        self.sound = None                  # the player that is sounding the alarm, if any
        self.no_sound = False              # this machine cannot play it: stop trying
        self.siren_pub.publish(String(data='off'))
        self.sealed_pub.publish(String(data='[]'))
        if self.enabled:
            self.create_timer(self.PERIOD_S, self.tick)
            self.create_timer(1.0, self.keep_sounding)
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
        self.custody = {}
        self.van = Walker('duba', self.van_route()[0], 0.0)
        self.team, self.scouts = [], []
        self.scout_target, self.found, self.guard_at, self.holder = {}, {}, {}, {}
        self.held_since, self.reported = {}, {}
        self.sealed = []
        self.siren_on = False
        self.hush()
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
    def gate(self) -> Tuple[float, float]:
        g = self.layout.surroundings.get('main_gate') or {}
        return float(g.get('from', 18.5)), float(g.get('to', 21.5))

    def gate_x(self) -> float:
        a, b = self.gate()
        return (a + b) / 2.0

    def gate_stop(self) -> XY:
        return gate_stop(self.fmin, *self.gate(), self.standoff)

    def van_route(self) -> List[XY]:
        """In from the west on the county road, then up the access road to the gate."""
        sur = self.layout.surroundings
        road_y = float((sur.get('county_road') or {}).get('y', -7.0))
        start_x = float((sur.get('bounds') or {}).get('min', [-40.0])[0]) / 2.0
        park = van_park(self.gate_stop())
        return [(start_x, road_y), (park[0], road_y), park]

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

    def on_custody(self, msg: Custody) -> None:
        self.custody[int(msg.track_id)] = int(msg.state)

    def intruder_inside(self) -> bool:
        """A hostile track inside the fence who is not already locked up."""
        return any(t.state == Track.STATE_TRACKED and t.classification == Track.CLASS_HOSTILE
                   and self.custody.get(int(t.id)) != Custody.DETAINED
                   and not outside_fence((t.position.x, t.position.y), self.fmin, self.fmax)
                   for t in self.tracks.values())

    def start(self, now: float) -> None:
        self.t0 = now
        self.phase = INBOUND
        self.van = Walker('duba', self.van_route()[0], 0.0)
        self.van.job = 'in drum spre poarta'
        # The two scouts drive in beside the van and leave it at the gate. They are real
        # vehicles in the world, so they cannot appear at the gate out of nothing.
        self.scouts = [Walker(n, self.beside_van(side), float(self.g('scout_speed')))
                       for n, side in (('CRC-1', 1.0), ('CRC-2', -1.0))]
        for w in self.scouts:
            w.job = 'vine cu duba'
        self.siren_on = True
        self.siren_pub.publish(String(data='on'))
        self.keep_sounding()
        self.get_logger().warn('ALARMA: intrus confirmat in baza. Echipa de interventie a plecat.')

    def siren_file(self) -> str:
        """The wav to sound: the one asked for, else the one in the package."""
        given = str(self.g('siren_sound') or '')
        if given:
            return given
        try:
            return os.path.join(get_package_share_directory('perimeter_defense_sim'),
                                'sounds', 'siren.wav')
        except Exception:                  # the package is not installed where we can see it
            return ''

    @staticmethod
    def player_args(path: str) -> Optional[List[str]]:
        """How to play one wav, with whatever this machine has. None when it has nothing.

        paplay first because that is what WSLg gives a Ubuntu under Windows, then plain ALSA,
        then ffplay, which comes with ffmpeg and is on a lot of machines that have neither.
        """
        if not path or not os.path.isfile(path):
            return None
        for name, args in (('paplay', [path]),
                           ('aplay', ['-q', path]),
                           ('ffplay', ['-nodisp', '-autoexit', '-loglevel', 'quiet', path])):
            found = shutil.which(name)
            if found:
                return [found] + args
        return None

    def keep_sounding(self) -> None:
        """The alarm sounds for as long as it is on: the wav is a few seconds, so play it again.

        Best effort on purpose. A simulation machine often has no sound card and no player at
        all, and an alarm nobody can hear is not a reason to fail: the state on /base/siren and
        the flashing marker are the parts the exercise depends on.
        """
        if not self.siren_on or not bool(self.g('siren_audio')):
            return self.hush()
        if self.no_sound:                  # nothing can play it here: said once, not again
            return
        if self.sound is not None and self.sound.poll() is None:
            return                         # still playing
        path = self.siren_file()
        args = self.player_args(path)
        if args is None:
            self.get_logger().info('sirena: fara sunet pe masina asta (lipseste paplay, aplay sau '
                                   'ffplay, ori fisierul); starea si markerul raman')
            self.no_sound = True
            return
        try:
            self.sound = subprocess.Popen(args, stdout=subprocess.DEVNULL,
                                          stderr=subprocess.DEVNULL)
        except OSError:
            self.get_logger().info(f'sirena: {args[0]} nu a pornit; starea si markerul raman')
            self.no_sound = True

    def hush(self) -> None:
        """Stop the alarm sounding (it was turned off, or the team stood down)."""
        if self.sound is not None and self.sound.poll() is None:
            self.sound.terminate()
        self.sound = None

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
        self.all_clear()
        self.report_outside(now)
        self.publish(now, t)

    def all_clear(self) -> None:
        """The alarm ends by itself once the work is done and nobody is inside any more.

        An alarm that never stops is not an alarm. The team stays where it is, but the
        siren goes quiet, the beacons go out and the band turns to the calm line."""
        if self.siren_on and self.phase == DONE and not self.intruder_inside():
            self.siren_on = False
            self.hush()
            self.siren_pub.publish(String(data='off'))
            self.get_logger().info('perimetru securizat: alarma se stinge')

    def beside_van(self, side: float) -> XY:
        """A place next to the van, across the way it is pointing."""
        p, h = self.van.position, self.van.heading
        off = float(self.g('convoy_spacing')) * side
        return (p[0] - math.sin(h) * off, p[1] + math.cos(h) * off)

    def drive_van(self, t: float) -> None:
        route = self.van_route()
        speed = route_speed(route, float(self.g('van_arrival_s')))
        self.van.position, self.van.heading = route_progress(route, speed * t)
        for w, side in zip(self.scouts, (1.0, -1.0)):
            w.position, w.heading = self.beside_van(side), self.van.heading
        if t >= float(self.g('van_arrival_s')):
            self.dismount()

    def dismount(self) -> None:
        """The team gets out in a line behind the van; the two scouts leave at once."""
        stop = self.gate_stop()
        park = van_park(stop)
        self.van.position, self.van.job = park, 'oprita la poarta'
        count = max(1, int(self.g('team_size')))
        spacing = float(self.g('team_spacing'))
        places = dismount_places(park, count, spacing)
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
        for w, anticlockwise in zip(self.scouts, (True, False)):
            name = w.name
            w.job = 'cauta bresa'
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
        if bool(self.g('gazebo')):
            self.drive_bodies()

    def drive_bodies(self) -> None:
        """Send the bodies in the world after the places the node has them in."""
        for w in self.team:
            pub, seen = self.actor_cmd.get(entity(w.name)), self.actor_pose.get(entity(w.name))
            if pub is None or seen is None:
                continue
            vx, vy = chase(seen, w.position, w.speed)
            pub.publish(Vector3(x=vx, y=vy, z=0.0))
        for w in [self.van] + self.scouts:
            pub, seen = self.car_cmd.get(entity(w.name)), self.car_pose.get(entity(w.name))
            if pub is None or seen is None:
                continue
            fast = w is self.van
            v, om = drive_to(seen, w.position, 8.0 if fast else 3.0, 1.6 if fast else 2.5)
            t = Twist()
            t.linear.x, t.angular.z = v, om
            pub.publish(t)

    def markers(self, now: float) -> List[Marker]:
        out: List[Marker] = self.siren_markers(now)
        out.append(self.box('van', 0, (self.van.position[0], self.van.position[1], 1.0),
                            (5.7, 2.4, 2.0), (0.25, 0.3, 0.22, 1.0)))
        # The labels are pushed apart on the map, not in height: the operator looks
        # straight down, so two labels at the same spot stay on top of each other.
        for k, w in enumerate(self.team):
            out.append(self.box('team', k, (w.position[0], w.position[1], 0.9),
                                (0.5, 0.5, 1.8), (0.45, 0.75, 1.0, 1.0)))
            out.append(self.label('team_text', k, (w.position[0], w.position[1] + LABEL_OFFSET, 2.3),
                                  f'{w.name} {w.job}'))
        for k, w in enumerate(self.scouts):
            out.append(self.box('scout', k, (w.position[0], w.position[1], 0.4),
                                (0.6, 0.5, 0.4), (1.0, 0.85, 0.2, 1.0)))
            out.append(self.label('scout_text', k, (w.position[0], w.position[1] - LABEL_OFFSET, 1.4),
                                  f'{w.name} {w.job}'))
        for k, (name, p) in enumerate(sorted(self.found.items())):
            done = name in self.sealed
            at = self.inward(p, BREACH_LABEL_IN)
            out.append(self.label('breach_text', k, (at[0], at[1], 2.6),
                                  f'BRESA {name.upper()}: ' + ('FIXATA' if done else 'GASITA')))
        return out

    def siren_markers(self, now: float) -> List[Marker]:
        """The alarm as the operator sees it: a band over the map and beacons on the roofs.

        Nothing is drawn across the base itself. The map has to stay readable while the
        alarm runs, so the words go in a strip above it, next to the title, and the only
        thing on the base are four beacons that blink in pairs, as rotating lights do.
        """
        period = float(self.g('siren_period_s'))
        on = self.siren_on and (now % (2.0 * period)) < period
        out: List[Marker] = []
        roofs = [b for b in self.layout.buildings
                 if b.name in ('command', 'barracks', 'hangar', 'workshop')] or self.layout.buildings
        for k, b in enumerate(roofs[:4]):
            lit = on if k % 2 == 0 else not on                # the pair alternates
            beacon = self.box('siren', k, (b.center[0], b.center[1], b.height + 0.8),
                              (0.55, 0.55, 0.55), (1.0, 0.12, 0.12, 0.95 if lit else 0.15))
            if not self.siren_on:
                # Once the alarm is over the beacons have to be taken off the map: a
                # marker that is no longer published stays where it was drawn.
                beacon.action = Marker.DELETE
            out.append(beacon)
        return out + self.alarm_band(now, on)

    def alarm_band(self, now: float, on: bool) -> List[Marker]:
        """The status band: one line, always the same words in the same place.

        The text does not change with the beat, only its colour: a line that rewrites
        itself every second is unreadable. The blinking is carried by the two end blocks.
        """
        w, y = float(self.layout.width), float(self.layout.height) + BAND_OVER_MAP
        h = 1.4
        t = max(0.0, now - (self.t0 if self.t0 is not None else now))
        clock = f'T+ {int(t) // 60:02d}:{int(t) % 60:02d}'
        if self.siren_on:
            line = ' | '.join(['ALARMA', 'INTRUS IN PERIMETRU',
                               PHASE_TEXT.get(self.phase, ''), clock])
            end = (1.0, 0.15, 0.15, 0.95 if on else 0.30)
            ink = ColorRGBA(r=1.0, g=0.30 if on else 0.55, b=0.30 if on else 0.55, a=1.0)
        else:
            line = ' | '.join(['PERIMETRU SECURIZAT',
                               f'BRESE FIXATE: {len(self.sealed)}', clock])
            end = (0.35, 0.75, 0.45, 0.85)
            ink = ColorRGBA(r=0.65, g=0.95, b=0.70, a=1.0)
        band = [
            self.box('siren_band', 0, (w / 2.0, y, 0.0), (w, h, 0.02), (0.05, 0.05, 0.06, 0.85)),
            self.box('siren_band', 1, (0.45, y, 0.03), (0.9, h, 0.03), end),
            self.box('siren_band', 2, (w - 0.45, y, 0.03), (0.9, h, 0.03), end),
        ]
        text = self.label('siren_band', 3, (w / 2.0, y, 0.12), line)
        text.scale.z = 0.8
        text.color = ink
        return band + [text]

    def inward(self, p: XY, d: float) -> XY:
        """A point d metres from p towards the middle of the base.

        Seen from above, a label is only separated from another by where it stands on the
        map: the height it is drawn at does nothing. The breach labels are therefore moved
        inside the fence, away from the scout and the soldier standing on the breach.
        """
        cx = (self.fmin[0] + self.fmax[0]) / 2.0
        cy = (self.fmin[1] + self.fmax[1]) / 2.0
        dx, dy = cx - p[0], cy - p[1]
        n = math.hypot(dx, dy) or 1.0
        return p[0] + d * dx / n, p[1] + d * dy / n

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
