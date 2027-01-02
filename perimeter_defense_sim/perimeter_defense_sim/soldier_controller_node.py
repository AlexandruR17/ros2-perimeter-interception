"""Own soldiers on foot (simulation side, common base).

Each soldier:
  - walks his patrol loop from zones.yaml (A* between the waypoints), or, if he is a
    quick reaction soldier (qrf), stands still at his post and only leaves it when he
    is sent to an incident;
  - carries a transponder: /perimeter/transponders, 1 Hz, ~1 m error;
  - stops and radios spot reports (/perimeter/spot_reports) when he sees an
    intruder inside the fence; he cannot stop the intruder himself;
  - when the defense reports a captured person (track NEUTRALIZED on
    /threats/tracks), the closest free soldier goes there, takes him over
    from the UGV, escorts him to the detention building and reports the
    custody by radio (/perimeter/custody), then returns to his patrol;
  - contain mode (P1): when a UGV in contact asks for personnel
    (PERSONNEL_REQUEST on /fleet/alerts), the quick reaction soldier (qrf,
    waiting at his post) or else the closest free soldier goes there, follows
    the latest reported position, reports ON_SCENE once within on_scene_distance
    of the intruder and waits next to him; when the operator has confirmed the
    hand-over (the track becomes NEUTRALIZED) he takes him over and escorts him
    to the detention building as above.
  - holds a breach (P3): when the fence sensor reports a crossing
    (FENCE_BREACH on /perimeter/fence_alert), a soldier is sent to stand inside
    the fence in front of that breach, facing out; after seal_time seconds of
    holding it the breach counts as taken over by the personnel, which he reports
    on /perimeter/breaches_held. Taking a breach over is not the same as closing
    it: shutting the way in is the reinforcement team's job (/perimeter/sealed,
    reinforcement:=true), because the incidents of an exercise are already under
    way and a man standing at the gap does not send them back. Hand-overs come
    first: a breach is given a holder only while more than handover_reserve
    soldiers stay free, and a holder is called back if a hand-over finds nobody
    else.

Simulated perception and the escort script use the true actor poses; the
defense algorithms only receive the radio reports and transponder fixes.
"""

from __future__ import annotations

import json
import math
import random
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Pose, Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from perimeter_defense_msgs.msg import Alert, Custody, Track, TrackArray, Transponder
from perimeter_defense_sim.path_planning import GridPlanner, plan_route
from perimeter_defense_sim.reinforcement import sealed_breaches
from perimeter_defense_sim.start_position import (TOPIC_REPORT, TOPIC_REQUEST, StartRequest,
                                                  report)
from perimeter_defense_sim.soldiers import (ObserverParams, SightingLog, breach_watch_post,
                                            breaches_to_hold, can_see, can_send_holder,
                                            holder_to_recall, loop_waypoints, nearest_breach,
                                            nearest_index, pick_captive, pursuit_step,
                                            reported_state)
from perimeter_defense_world.geometry import load_layout

XY = Tuple[float, float]
CAPTURED_STATES = ('captured', 'stopped')
FREE_INTRUDER = ('walking', 'running', 'evading', 'stopped', 'captured', 'reached_target', 'exfiltrating')


@dataclass
class SoldierState:
    name: str
    callsign: str
    patrol: List[XY]
    cmd_pub: object
    state_pub: object
    sightings: SightingLog
    mode: str = 'patrol'            # patrol, observing, dispatched, responding, on_scene, escorting,
    #                                 handover, holding, returning
    path: List[XY] = field(default_factory=list)
    seg: int = 0
    pose: Optional[XY] = None
    track_id: int = 0
    captive: str = ''
    mode_since: float = 0.0
    request_time: float = 0.0       # latest personnel request followed (responding)
    post: Optional[XY] = None       # fixed post: he waits here instead of patrolling
    breach: str = ''                # the breach he was sent to hold
    breach_post: Optional[XY] = None  # where he stands to hold it


class SoldierControllerNode(Node):
    def __init__(self) -> None:
        super().__init__('soldier_controller')
        self.declare_parameter('zones_file', '')
        self.declare_parameter('soldiers', [''])           # empty: all soldiers in zones.yaml
        self.declare_parameter('intruders', ['intruder1'])
        self.declare_parameter('walk_speed', 1.2)
        self.declare_parameter('hurry_speed', 2.0)
        self.declare_parameter('escort_speed', 1.0)
        self.declare_parameter('lookahead', 0.6)
        self.declare_parameter('observe_range', 12.0)
        self.declare_parameter('observe_time', 1.0)
        self.declare_parameter('report_period', 4.0)
        self.declare_parameter('report_std', 1.5)          # m, position error of a sighting
        self.declare_parameter('report_delay', 1.0)        # s, radio delay
        self.declare_parameter('transponder_period', 1.0)
        self.declare_parameter('transponder_std', 1.0)
        self.declare_parameter('pickup_distance', 1.6)
        self.declare_parameter('captive_search_radius', 4.0)
        self.declare_parameter('seed', 7)
        self.declare_parameter('qrf', ['qrf1'])             # quick reaction soldiers, sent first
        self.declare_parameter('on_scene_distance', 2.0)    # m from the intruder: ON_SCENE
        self.declare_parameter('request_timeout', 30.0)     # s without a new request: go back
        self.declare_parameter('post_tolerance', 0.3)       # m, how exactly he keeps his post
        self.declare_parameter('breach_standoff', 1.5)      # m inside the fence, facing out
        self.declare_parameter('breach_sighting_m', 12.0)   # m: first seen this close to a
                                                            #   breach means he came through it
        self.declare_parameter('seal_time', 20.0)           # s of holding before taken over
        self.declare_parameter('handover_reserve', 1)       # soldiers kept free for hand-overs:
        #   five soldiers, two breaches in the scenarios, so two hold the breaches and three
        #   are left, of whom at most two are walking somebody to the detention building at
        #   the same time. A reserve of two would let only one breach be held at a time, and
        #   the second would never be taken over.

        g = lambda n: self.get_parameter(n).value   # noqa: E731
        self.layout = load_layout(g('zones_file') or None)
        self.planner = GridPlanner(self.layout)
        self.rng = random.Random(int(g('seed')))
        self.walk, self.hurry, self.escort = float(g('walk_speed')), float(g('hurry_speed')), \
            float(g('escort_speed'))
        self.lookahead = float(g('lookahead'))
        self.observe_range = float(g('observe_range'))
        self.report_std, self.report_delay = float(g('report_std')), float(g('report_delay'))
        self.tx_period, self.tx_std = float(g('transponder_period')), float(g('transponder_std'))
        self.pickup_d = float(g('pickup_distance'))
        self.search_r = float(g('captive_search_radius'))
        self.qrf = set(n for n in g('qrf') if n)
        self.on_scene_d = float(g('on_scene_distance'))
        self.request_timeout = float(g('request_timeout'))
        self.post_tol = float(g('post_tolerance'))
        self.breach_standoff = float(g('breach_standoff'))
        self.breach_sighting_m = float(g('breach_sighting_m'))
        self.breach_centres = {br.name: br.center(self.layout.fence_min, self.layout.fence_max)
                               for br in self.layout.breaches}
        self.seal_s = float(g('seal_time'))
        self.reserve = int(g('handover_reserve'))
        self.neutralized: set = set()
        obs = ObserverParams(self.observe_range, float(g('observe_time')), float(g('report_period')))

        names = [n for n in g('soldiers') if n] or list(self.layout.soldiers)
        self.soldiers: Dict[str, SoldierState] = {}
        for n in names:
            spec = self.layout.soldiers[n]
            # A quick reaction soldier holds a post: the first point of his route is the
            # place he stands at (the second one only tells the world which way he faces),
            # so his "patrol" is that single place and he walks nowhere until he is sent.
            post = (float(spec.route[0][0]), float(spec.route[0][1])) if n in self.qrf else None
            patrol = [post, post] if post else plan_route(self.planner, loop_waypoints(spec.route))
            self.soldiers[n] = SoldierState(
                name=n, callsign=spec.callsign, patrol=patrol, post=post,
                cmd_pub=self.create_publisher(Vector3, f'/actor/{n}/cmd_vel', 10),
                state_pub=self.create_publisher(String, f'/sim/actors/{n}/state', 10),
                sightings=SightingLog(obs))
            self.soldiers[n].path = self.soldiers[n].patrol
            self.create_subscription(Pose, f'/sim/actors/{n}/pose',
                                     lambda m, n=n: self.on_soldier_pose(n, m), 10)

        self.intruders: List[str] = list(g('intruders'))
        self.intruder_pose: Dict[str, XY] = {}
        self.intruder_state: Dict[str, str] = {}
        self.escort_pub: Dict[str, object] = {}
        for a in self.intruders:
            self.create_subscription(Pose, f'/sim/actors/{a}/pose',
                                     lambda m, a=a: self.intruder_pose.__setitem__(
                                         a, (m.position.x, m.position.y)), 10)
            self.create_subscription(String, f'/sim/actors/{a}/state',
                                     lambda m, a=a: self.intruder_state.__setitem__(a, m.data), 10)
            self.escort_pub[a] = self.create_publisher(String, f'/sim/actors/{a}/escort', 10)

        self.handled: Dict[int, str] = {}           # track id -> soldier
        self.custody: Dict[int, Custody] = {}       # latest custody report per track
        self.radio_queue: List[Tuple[float, Alert]] = []
        self.report_id = 0
        self.spot_pub = self.create_publisher(Alert, '/perimeter/spot_reports', 10)
        self.tx_pub = self.create_publisher(Transponder, '/perimeter/transponders', 20)
        self.custody_pub = self.create_publisher(Custody, '/perimeter/custody', 10)
        self.crossed: List[str] = []                # breaches reported crossed, in order
        self.first_seen: Dict[int, XY] = {}         # track -> where it was first seen
        self.held_since: Dict[str, float] = {}      # breach -> since when a soldier stands on it
        self.held: List[str] = []                   # breaches taken over by our own people
        self.sealed_others: List[str] = []          # breaches the reinforcement team closed
        self.held_sent = ''                         # the last payload we published
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.held_pub = self.create_publisher(String, '/perimeter/breaches_held', latched)
        self.create_subscription(String, '/perimeter/sealed', self.on_sealed, latched)
        self.create_subscription(TrackArray, '/threats/tracks', self.on_tracks, 10)
        self.create_subscription(Alert, '/fleet/alerts', self.on_fleet_alert, 10)
        self.create_subscription(Alert, '/perimeter/fence_alert', self.on_fence_alert, 10)
        self.create_subscription(String, '/saii4/rulare', self.on_rulare, 10)
        self.start = StartRequest()
        self.start_pub = self.create_publisher(String, TOPIC_REPORT, 10)
        self.create_subscription(Bool, TOPIC_REQUEST, self.on_return, 10)
        self.create_timer(0.1, self.tick)
        self.create_timer(self.tx_period, self.send_transponders)
        self.create_timer(1.0, self.repeat_custody)
        self.get_logger().info(f'soldiers: {", ".join(s.callsign for s in self.soldiers.values())}')

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_soldier_pose(self, name: str, msg: Pose) -> None:
        self.soldiers[name].pose = (msg.position.x, msg.position.y)

    # -- captured persons -----------------------------------------------------
    def free_soldiers(self) -> List[SoldierState]:
        return [s for s in self.soldiers.values()
                if s.mode in ('patrol', 'observing', 'returning') and s.pose]

    def on_fleet_alert(self, msg: Alert) -> None:
        """A UGV in contact asks for personnel: send the QRF (or the closest free soldier)."""
        if msg.type != Alert.TYPE_PERSONNEL_REQUEST:
            return
        tid, pos, now = int(msg.track_id), (msg.position.x, msg.position.y), self.now_s()
        s = self.soldiers.get(self.handled.get(tid, ''))
        if s is not None:
            if s.mode == 'responding' and s.track_id == tid:
                s.request_time = now
                if math.dist(s.path[-1], pos) > 1.5:          # he moved: new path
                    s.path, s.seg = self.planner.plan(s.pose, pos) or [s.pose, pos], 0
            return
        free = self.free_soldiers()
        if not free:
            # Nobody free at all: a soldier comes off a breach. Interception is worth
            # nothing without somebody to take the person over, and a breach left open
            # for a minute can be taken again; a person nobody takes over walks away.
            h = self.holders()
            cine = holder_to_recall([x.name for x in h], {x.name: x.breach for x in h},
                                    sorted(set(self.held) | set(self.sealed_others)))
            if cine is None:
                return
            self.send_home(self.soldiers[cine])
            free = self.free_soldiers()
            if not free:
                return
        qrf = [f for f in free if f.name in self.qrf]
        s = min(qrf or free, key=lambda f: math.dist(f.pose, pos))
        path = self.planner.plan(s.pose, pos)
        if path is None:
            return
        self.handled[tid] = s.name
        s.track_id, s.captive, s.request_time = tid, '', now
        self.set_mode(s, 'responding', path)
        self.report_custody(s, Custody.DISPATCHED)
        self.get_logger().warn(f'{s.callsign}: responding to {msg.source} for T{tid}')

    def on_tracks(self, msg: TrackArray) -> None:
        for t in msg.tracks:
            self.note_breach(t)
            if t.state == Track.STATE_NEUTRALIZED:
                self.neutralized.add(int(t.id))
            if t.state != Track.STATE_NEUTRALIZED or int(t.id) in self.handled:
                continue
            free = self.free_soldiers()
            if not free:
                return
            pos = (t.position.x, t.position.y)
            s = min(free, key=lambda s: math.dist(s.pose, pos))
            path = self.planner.plan(s.pose, pos)
            if path is None:
                continue
            self.handled[int(t.id)] = s.name
            s.track_id, s.captive = int(t.id), ''
            self.set_mode(s, 'dispatched', path)
            self.report_custody(s, Custody.DISPATCHED)
            self.get_logger().warn(f'{s.callsign}: on the way to captured T{t.id}')

    def report_custody(self, s: SoldierState, state: int) -> None:
        c = Custody(track_id=s.track_id, escort=s.callsign, state=state)
        c.header.stamp, c.header.frame_id = self.get_clock().now().to_msg(), 'map'
        if s.pose:
            c.position.x, c.position.y = s.pose
        self.custody[s.track_id] = c
        self.custody_pub.publish(c)

    def repeat_custody(self) -> None:
        # Radio reports are repeated so late listeners (dashboard) know the state.
        for c in self.custody.values():
            self.custody_pub.publish(c)

    # -- main loop ------------------------------------------------------------
    def set_mode(self, s: SoldierState, mode: str, path: Optional[List[XY]] = None) -> None:
        if mode != s.mode:
            self.get_logger().info(f'{s.callsign}: {mode}')
        s.mode, s.mode_since = mode, self.now_s()
        if path is not None:
            s.path, s.seg = path, 0

    def tick(self) -> None:
        now = self.now_s()
        if now <= 0.0:
            return
        for s in self.soldiers.values():
            if s.pose is None:
                continue
            self.observe(s, now)
            self.step(s, now)
            s.state_pub.publish(String(data=reported_state(s.mode, s.post is not None)))
        self.man_breaches(now)
        self.flush_radio(now)

    def observe(self, s: SoldierState, now: float) -> None:
        visible = {}
        for a in self.intruders:
            p = self.intruder_pose.get(a)
            free = self.intruder_state.get(a, '') in ('walking', 'running')
            visible[a] = bool(p and free and can_see(self.layout, s.pose, p, self.observe_range))
        for a in s.sightings.update(visible, now):
            x, y = self.intruder_pose[a]
            self.report_id += 1
            alert = Alert(id=self.report_id, type=Alert.TYPE_SPOT_REPORT,
                          severity=Alert.SEVERITY_WARNING, source=f'soldier/{s.callsign}',
                          uncertainty=self.report_std * 1.3,
                          text=f'{s.callsign}: intruder sighted')
            alert.header.stamp, alert.header.frame_id = self.get_clock().now().to_msg(), 'map'
            alert.position.x = x + self.rng.gauss(0.0, self.report_std)
            alert.position.y = y + self.rng.gauss(0.0, self.report_std)
            self.radio_queue.append((now + self.report_delay, alert))
        # A patrolling soldier who sees an intruder stops to watch and report.
        if s.mode in ('patrol', 'observing'):
            self.set_mode(s, 'observing' if any(visible.values()) else 'patrol')

    def flush_radio(self, now: float) -> None:
        due = [a for t, a in self.radio_queue if t <= now]
        self.radio_queue = [(t, a) for t, a in self.radio_queue if t > now]
        for a in due:
            self.spot_pub.publish(a)
            self.get_logger().warn(f'{a.text} at ({a.position.x:.1f}, {a.position.y:.1f})')

    def step(self, s: SoldierState, now: float) -> None:
        if s.mode == 'observing':
            self.send(s, (0.0, 0.0))
            return
        if s.mode == 'holding':
            self.step_holding(s)
            return
        if s.mode == 'patrol' and s.post:
            self.hold_post(s)
            return
        if s.mode == 'patrol':
            v, s.seg, done = pursuit_step(s.pose, s.path, s.seg, self.lookahead, self.walk)
            if done:
                s.seg = 0
            self.send(s, v)
            return
        if s.mode == 'returning':
            v, s.seg, done = pursuit_step(s.pose, s.path, s.seg, self.lookahead, self.walk)
            if done:
                i = 0 if s.post else nearest_index(s.patrol, s.pose)
                self.set_mode(s, 'patrol', s.patrol)
                s.seg = min(i, len(s.patrol) - 2)
            self.send(s, v)
            return
        if s.mode == 'dispatched':
            self.step_dispatched(s, now)
            return
        if s.mode in ('responding', 'on_scene'):
            self.step_responding(s, now)
            return
        if s.mode == 'escorting':
            v, s.seg, done = pursuit_step(s.pose, s.path, s.seg, self.lookahead, self.escort)
            self.send(s, v)
            if done:
                self.escort_pub[s.captive].publish(String(data='cell'))
                self.set_mode(s, 'handover')
            return
        if s.mode == 'handover':
            self.send(s, (0.0, 0.0))
            self.escort_pub[s.captive].publish(String(data='cell'))
            if self.intruder_state.get(s.captive) == 'detained' or now - s.mode_since > 10.0:
                self.report_custody(s, Custody.DETAINED)
                self.get_logger().warn(f'{s.callsign}: T{s.track_id} detained')
                self.go_back(s)

    def held_by_others(self, s: SoldierState) -> set:
        """Whom the other soldiers already hold: a person is taken over once, by one man."""
        return {o.captive for o in self.soldiers.values() if o.captive and o is not s}

    def step_dispatched(self, s: SoldierState, now: float) -> None:
        held = self.held_by_others(s)
        captured = {a: p for a, p in self.intruder_pose.items()
                    if self.intruder_state.get(a) in CAPTURED_STATES and a not in held}
        target = s.path[-1]
        captive = pick_captive(captured, target, self.search_r)
        if captive and math.dist(s.pose, captured[captive]) <= self.pickup_d:
            s.captive = captive
            self.escort_pub[captive].publish(String(data=s.name))
            path = self.planner.plan(s.pose, self.layout.detention.entry)
            self.set_mode(s, 'escorting', path or [s.pose, self.layout.detention.entry])
            self.report_custody(s, Custody.ESCORTING)
            self.get_logger().warn(f'{s.callsign}: took over T{s.track_id}, escorting to detention')
            return
        v, s.seg, done = pursuit_step(s.pose, s.path, s.seg, self.lookahead, self.hurry)
        self.send(s, v)
        if done and captive is None:
            self.get_logger().warn(f'{s.callsign}: nobody to take over at T{s.track_id}')
            self.go_back(s)

    def nearest_intruder(self, s: SoldierState) -> Optional[str]:
        held = self.held_by_others(s)
        cands = {a: p for a, p in self.intruder_pose.items()
                 if self.intruder_state.get(a) in FREE_INTRUDER and a not in held}
        return min(cands, key=lambda a: math.dist(cands[a], s.pose), default=None)

    def step_responding(self, s: SoldierState, now: float) -> None:
        """Contain mode: go to the UGV in contact, stand next to the intruder, take him
        over once the hand-over is confirmed (track NEUTRALIZED)."""
        a = self.nearest_intruder(s)
        d = math.dist(self.intruder_pose[a], s.pose) if a else math.inf
        if s.mode == 'responding':
            if d <= self.on_scene_d:
                self.set_mode(s, 'on_scene')
                self.report_custody(s, Custody.ON_SCENE)
                self.get_logger().warn(f'{s.callsign}: on scene next to T{s.track_id}, '
                                       'waiting for the hand-over')
            elif now - s.request_time > self.request_timeout:
                self.get_logger().warn(f'{s.callsign}: no more requests for T{s.track_id}, going back')
                self.handled.pop(s.track_id, None)
                self.custody.pop(s.track_id, None)
                self.go_back(s)
                return
            else:
                v, s.seg, _ = pursuit_step(s.pose, s.path, s.seg, self.lookahead, self.hurry)
                self.send(s, v)
                return
        # On scene: keep next to him (he may still move), take him over when confirmed.
        if a is None:
            self.send(s, (0.0, 0.0))
            return
        p = self.intruder_pose[a]
        if s.track_id in self.neutralized and d <= self.on_scene_d + 0.5:
            s.captive = a
            self.escort_pub[a].publish(String(data=s.name))
            path = self.planner.plan(s.pose, self.layout.detention.entry)
            self.set_mode(s, 'escorting', path or [s.pose, self.layout.detention.entry])
            self.report_custody(s, Custody.ESCORTING)
            self.get_logger().warn(f'{s.callsign}: took over T{s.track_id}, escorting to detention')
            return
        if d > 1.5:
            speed = min(self.hurry, (d - 1.5) * 2.0)
            self.send(s, ((p[0] - s.pose[0]) / d * speed, (p[1] - s.pose[1]) / d * speed))
        else:
            self.send(s, (0.0, 0.0))

    # -- holding a breach -----------------------------------------------------
    def note_breach(self, t: Track) -> None:
        """Remember which breach a new track came through, from where it first showed.

        Own personnel are left out: a soldier who steps out through a gap in the
        fence has not broken into the base.
        """
        tid = int(t.id)
        if tid in self.first_seen or t.classification == Track.CLASS_FRIEND:
            return
        self.first_seen[tid] = (t.position.x, t.position.y)
        name = nearest_breach(self.breach_centres, self.first_seen[tid], self.breach_sighting_m)
        if name and name not in self.crossed:
            self.crossed.append(name)

    def on_fence_alert(self, msg: Alert) -> None:
        """The fence sensor says which breach was crossed: it needs a human on it."""
        if msg.type != Alert.TYPE_FENCE_BREACH:
            return
        name = msg.source.split('/')[-1]
        if name and name not in self.crossed:
            self.crossed.append(name)

    def on_return(self, msg: Bool) -> None:
        """The next exercise starts with everybody at his post (start_position.py). Whoever
        still walks somebody to the cell finishes that first and then goes back."""
        if self.start.update(msg.data, self.now_s()):
            for st in self.holders():
                self.send_home(st)
            self.crossed = []
        if msg.data:
            posted = [s for s in self.soldiers.values() if s.post]
            there = all(s.mode in ('patrol', 'observing') and s.pose
                        and math.dist(s.pose, s.post) <= 2 * self.post_tol for s in posted)
            self.start_pub.publish(String(data=report('soldiers', there)))

    def on_rulare(self, msg: String) -> None:
        """A new run of the exercise: the breaches of the previous one are history.

        Without this the base would start its second mission with every breach of
        the first one still taken over, and the end state of that mission would be
        read off men who are no longer standing there. The emulators of the
        exercise listen on this topic for the same reason.
        """
        for st in self.holders():
            self.send_home(st)
        # A man still walking somebody to the cell belongs to the mission that is over.
        # Left alone he keeps reporting that person in custody and keeps publishing
        # 'cell' on his escort topic - and the next mission's intruder carries the same
        # id, so he would be put in the cell without anyone ever having taken him over.
        for st in self.soldiers.values():
            if st.captive or st.mode in ('escorting', 'handover'):
                self.go_back(st)
        self.intruder_state = {}
        self.crossed, self.held_since, self.first_seen = [], {}, {}
        self.held, self.sealed_others = [], []
        self.publish_held([])

    def on_sealed(self, msg: String) -> None:
        """Which breaches the reinforcement team has closed, when it is out there.

        Only to decide whom to call back: a soldier standing on a breach that is
        already closed is the first one a hand-over takes away from his post.
        """
        try:
            self.sealed_others = sorted(set(json.loads(msg.data)))
        except ValueError:
            pass

    def breach_point(self, name: str) -> Optional[XY]:
        """Where a soldier stands to hold a breach: inside the fence, beside the gap."""
        br = self.layout.breach_by_name(name)
        if br is None:
            return None
        return breach_watch_post(br.side, br.start, br.end, self.layout.fence_min,
                                 self.layout.fence_max, self.breach_standoff,
                                 tuple(self.layout.objective_target))

    def holders(self) -> List[SoldierState]:
        """The soldiers sent to a breach, oldest order first."""
        return sorted((s for s in self.soldiers.values() if s.mode == 'holding'),
                      key=lambda s: s.mode_since)

    def man_breaches(self, now: float) -> None:
        """Send somebody to each open breach, and report the ones held long enough."""
        if self.start.active(now):
            return                          # everybody is called back to his post
        tinute = [s.breach for s in self.holders()]
        for name in breaches_to_hold(self.crossed, tinute):
            free = self.free_soldiers()
            if not can_send_holder(len(free), self.reserve):
                break
            point = self.breach_point(name)
            if point is None:
                self.crossed = [b for b in self.crossed if b != name]   # no such breach
                continue
            s = min(free, key=lambda f: math.dist(f.pose, point))
            path = self.planner.plan(s.pose, point)
            if path is None:
                continue
            s.breach, s.breach_post = name, point
            self.set_mode(s, 'holding', path)
            self.get_logger().warn(f'{s.callsign}: holding the {name} breach')
        # The clock of a breach starts when its soldier is actually standing on it,
        # not when he set off: twenty seconds of walking seal nothing.
        pe_loc = {s.breach for s in self.holders()
                  if s.breach_post and s.pose and math.dist(s.pose, s.breach_post) <= self.post_tol}
        for name in sorted(pe_loc):
            self.held_since.setdefault(name, now)
        for name in [n for n in self.held_since if n not in pe_loc]:
            del self.held_since[name]               # he was called away: it is open again
        self.publish_held(sealed_breaches(self.held_since, now, self.seal_s))

    def publish_held(self, ours: List[str]) -> None:
        """Report the breaches our own people have taken over, on our own topic.

        Not on /perimeter/sealed: that one says the way in is shut, the emulated
        intruders of an exercise read it, and a mission has to play out exactly as
        it did in every measured run.
        """
        nou = [n for n in ours if n not in self.held]
        self.held = sorted(set(self.held) | set(ours))
        for n in nou:
            self.get_logger().warn(f'the {n} breach is held by the personnel')
        data = json.dumps(self.held)
        if data != self.held_sent:
            self.held_sent = data
            self.held_pub.publish(String(data=data))

    def step_holding(self, s: SoldierState) -> None:
        """Walk to the breach, then stand on it facing out."""
        if s.breach_post is None:
            self.send_home(s)
            return
        if math.dist(s.pose, s.breach_post) <= self.post_tol:
            self.send(s, (0.0, 0.0))
            return
        v, s.seg, done = pursuit_step(s.pose, s.path, s.seg, self.lookahead, self.walk)
        if done and math.dist(s.pose, s.breach_post) > self.post_tol:
            d = math.dist(s.pose, s.breach_post)
            v = ((s.breach_post[0] - s.pose[0]) / d * self.walk,
                 (s.breach_post[1] - s.pose[1]) / d * self.walk)
        self.send(s, v)

    def send_home(self, s: SoldierState) -> None:
        """Off the breach and back where he came from."""
        if s.breach:
            self.get_logger().warn(f'{s.callsign}: off the {s.breach} breach')
        s.breach, s.breach_post = '', None
        back = s.post or s.patrol[nearest_index(s.patrol, s.pose)]
        self.set_mode(s, 'returning', self.planner.plan(s.pose, back) or [s.pose, back])

    def hold_post(self, s: SoldierState) -> None:
        """Stand still at the post; only step back onto it if he drifted off."""
        d = math.dist(s.pose, s.post)
        if d <= self.post_tol:
            self.send(s, (0.0, 0.0))
            return
        speed = min(self.walk, d * 2.0)
        self.send(s, ((s.post[0] - s.pose[0]) / d * speed, (s.post[1] - s.pose[1]) / d * speed))

    def go_back(self, s: SoldierState) -> None:
        back = s.post or s.patrol[nearest_index(s.patrol, s.pose)]
        path = self.planner.plan(s.pose, back)
        s.track_id, s.captive = 0, ''
        self.set_mode(s, 'returning', path or [s.pose, back])

    def send(self, s: SoldierState, v: Tuple[float, float]) -> None:
        s.cmd_pub.publish(Vector3(x=float(v[0]), y=float(v[1]), z=0.0))

    def send_transponders(self) -> None:
        stamp = self.get_clock().now().to_msg()
        for s in self.soldiers.values():
            if s.pose is None:
                continue
            m = Transponder(id=s.callsign, accuracy=self.tx_std)
            m.header.stamp, m.header.frame_id = stamp, 'map'
            m.position.x = s.pose[0] + self.rng.gauss(0.0, self.tx_std)
            m.position.y = s.pose[1] + self.rng.gauss(0.0, self.tx_std)
            self.tx_pub.publish(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SoldierControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
