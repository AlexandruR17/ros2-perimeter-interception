#!/usr/bin/env python3
"""SAII4.0 P3 - emulator: the intruders of a mission and their (emulated) detection.

The P2 emulator scripted one intruder. A P3 mission has several incidents, so
this node walks all the intruders of the current mission at the same time: it
reads them from date/scenarii.json when the mission announces its start on
/saii4/rulare, the same way the course example reads its posts.

What does not come from the simulation: the people and the perception chain
that sees them (fence sensor + lidar person detector). As at P2, and following
the review of P1 ("detection and identification may be emulated"), this node
replaces both:

  * every intruder of the mission enters through his breach at his alarm time
    (alarma_s, seconds from the start of the mission) and walks to the
    ammunition depot on an A* route over the base layout, at his own speed;
  * their positions are published as person detections on /perimeter/detections
    (perimeter_defense_msgs/DetectionArray, map frame, 10 Hz, 0.10 m noise), the
    interface the lidar person detector feeds. Tracking (Kalman), IFF and the
    role allocation are the real nodes of the project, and they are what turns
    these detections into the tracks the mission decides on;
  * their reaction to a UGV warning is scripted as in P1 (on_warning stop): an
    intruder stops when a ROBOT_WARNING alert is issued within 3 m of him by a
    UGV that is itself within 5 m (/fleet/alerts);
  * they are bodies: an intruder does not walk through a UGV standing in his
    way (he waits while a UGV is within 0.9 m ahead of him). They are not in
    Gazebo, so the lidar and the Nav2 costmaps do not see them;
  * once a track is neutralized (/threats/neutralize, the hand-over to the GIR)
    the intruder it belongs to is in custody: no more detections from him, and he
    walks with the soldier who took him over until that soldier reports him in the
    cell (/sim/actors/<id>/escort), which is when he leaves the simulation;
  * every intruder is also published on /sim/actors/<id>/pose and
    /sim/actors/<id>/state, the topics a Gazebo actor would publish, so the
    soldiers of the GIR can walk to the person they were sent to and report on
    scene. Launch with emulated_intruders:=I1,I2,I3 for the soldier to read them.

Injected failure (scenario "esec", the P1 failure "intruder lost from
tracking"): ESEC_MISIUNE_DUPA_S seconds into the mission, the intruder nearest
to a UGV - the one being engaged - hides behind the buildings and stops being
detected. After the mission recovers (/saii4/repune) he is visible again, from
where he hid.

Evaluation only, never read by a decision node: the true state of every
intruder on /sim/emulated/intrusi (String, JSON), plus RViz markers on
/sim/truth_markers. The test test_no_ground_truth.py of the package checks
that the project's own nodes do not subscribe to these.
"""
import json
import math
import os
import random

from geometry_msgs.msg import Pose
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String, UInt32
from visualization_msgs.msg import Marker, MarkerArray

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from perimeter_defense_msgs.msg import Alert, Detection, DetectionArray, TrackArray
from perimeter_defense_sim.path_planning import GridPlanner, plan_route
from perimeter_defense_sim.reinforcement import fence_crossing, walk_limit
from perimeter_defense_world.geometry import load_layout
from saii4 import DIR_PROIECT, EmulatorBaza, ruleaza

VISIBLE = ('walking', 'stopped', 'at_objective', 'blocked')
# Handed over to the personnel and walked to the detention building: he is held, he is no
# longer detected, and he is still a body in the base until he is inside the building.
CUSTODIE = 'custody'
# The state of an intruder, in the words a Gazebo actor uses, for the soldier controller.
STARE_ACTOR = {'waiting': 'waiting', 'walking': 'walking', 'stopped': 'stopped',
               'at_objective': 'reached_target', 'hidden': 'hidden', 'removed': 'detained',
               CUSTODIE: 'captured',      # taken over, on his way to the cell
               'blocked': 'stopped'}      # standing at a breach the reinforcement team sealed


class Intrus:
    """One scripted intruder: his route, where he is on it and what he is doing."""

    def __init__(self, spec, path, speed, fence=None):
        self.id = spec['id']
        self.bresa = spec.get('bresa', 'north')
        self.alarma_s = float(spec.get('alarma_s', 0.0))
        self.path = path
        self.length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        self.speed = speed
        self.state = 'waiting'
        self.s = 0.0                 # m walked along the route
        self.pos = path[0]
        self.t_contact = None        # s from the start of the mission, when he stopped
        self.t_obiectiv = None       # ... when he reached the depot
        self.marja = None            # s he would still have needed, when he was stopped
        # Where his route gets into the base. Only used when his breach is sealed behind
        # him: then he may not walk past it (see limita_m).
        self.s_gard = fence_crossing(path, *fence) if fence else 0.0

    def point_at(self, s):
        for a, b in zip(self.path, self.path[1:]):
            d = math.dist(a, b)
            if s <= d and d > 0:
                return (a[0] + (b[0] - a[0]) * s / d, a[1] + (b[1] - a[1]) * s / d)
            s -= d
        return self.path[-1]

    def ramas_m(self):
        return max(0.0, self.length - self.s)

    def t_obiectiv_s(self):
        """True seconds he still needs to reach the depot. Evaluation only."""
        return self.ramas_m() / self.speed if self.state == 'walking' else math.inf


class Emulator(EmulatorBaza):
    NUME = 'emulator_intrusi'
    PERIOADA_S = 0.1           # 10 Hz, as the lidar person detector

    def configureaza(self):
        p = self.declare_parameter
        p('scenarii', os.path.join(DIR_PROIECT, 'date', 'scenarii.json'))
        p('robots', ['lup2', 'lup3'])
        p('viteza', 1.3)                   # m/s, default walking speed of an intruder
        p('noise', 0.10)                   # m, one sigma, emulated detection error
        p('target_radius', 0.9)            # m, he is at the objective this close to the depot entrance
        p('warn_radius', 3.0)              # m, the warning must be issued this close to him
        p('robot_radius', 5.0)             # m, the warning UGV must be this close
        p('stop_radius', 0.9)              # m, a UGV this close ahead of him blocks his way
        p('misiune_pas', 1)                 # ./2_pas.sh: a step on its own plays the first
                                            #   task of this mission, one intruder, as at P2
        self.robots = list(self.g('robots'))
        self.layout = load_layout()
        self.target = self.layout.objective_target
        self.planner = GridPlanner(self.layout)
        self.rute = {}                     # (bresa, ruta) -> path, planned once and reused
        self.intrusi = {}                  # id -> Intrus, for the current mission
        self.rng = random.Random(3)
        self.t0 = None                     # start of the mission (announcement on /saii4/rulare)
        self.t_last = None
        self.robot_pos = {}
        self.track_pos = {}                # track id -> last position, to find whom a neutralize hits
        self.escorta = {}                  # intruder id -> the soldier walking him, or 'cell'
        self.soldat_pos = {}               # soldier -> position, so his captive walks with him

        self.det_pub = self.create_publisher(DetectionArray, '/perimeter/detections', 10)
        # One pair of actor topics per intruder of the whole file: the nodes are created once,
        # while the people change from one mission to the next.
        self.actor_pub = {}
        for nume in self.toti_intrusii():
            self.actor_pub[nume] = (self.create_publisher(Pose, f'/sim/actors/{nume}/pose', 10),
                                    self.create_publisher(String, f'/sim/actors/{nume}/state', 10))
            # Which soldier is walking him, the topic a Gazebo actor would follow: his name
            # while he is being escorted, then 'cell' when he is at the detention building.
            self.create_subscription(String, f'/sim/actors/{nume}/escort',
                                     lambda m, n=nume: self.pe_escorta(n, m.data.strip()), 10)
        for soldat in self.layout.soldiers:
            self.create_subscription(Pose, f'/sim/actors/{soldat}/pose',
                                     lambda m, s=soldat: self.soldat_pos.__setitem__(
                                         s, (m.position.x, m.position.y)), 10)
        self.truth_pub = self.create_publisher(String, '/sim/emulated/intrusi', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/sim/truth_markers', 10)
        for r in self.robots:
            self.create_subscription(Pose, f'/sim/ground_truth/{r}/pose',
                                     lambda m, r=r: self.robot_pos.__setitem__(r, (m.position.x, m.position.y)), 10)
        self.create_subscription(Alert, '/fleet/alerts', self.on_alert, 10)
        self.create_subscription(UInt32, '/threats/neutralize', self.on_neutralize, 10)
        # Where each track is, so a neutralize message can be matched to the right intruder.
        self.create_subscription(TrackArray, '/threats/tracks', self.on_tracks, 10)
        self.create_subscription(String, '/sim/emulated/predare', self.on_predare, 10)
        # Breaches the reinforcement team has sealed, if it was started at all
        # (reinforcement:=true). Nothing publishes here otherwise, so the intruders walk
        # exactly as they did in every measured run.
        self.brese_fixate = set()
        self.create_subscription(String, '/perimeter/sealed', self.on_sealed,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.get_logger().info('scripted intruders, emulated detection: waiting for the mission')

    def g(self, nume):
        return self.get_parameter(nume).value

    def toti_intrusii(self):
        """Every intruder name in the scenario file, in order, without repeats."""
        with open(self.g('scenarii'), encoding='utf-8') as f:
            misiuni = json.load(f)['misiuni']
        nume = []
        for m in misiuni:
            for s in m['sarcini']:
                if s['id'] not in nume:
                    nume.append(s['id'])
        return nume

    # -- mission control ----------------------------------------------------
    def _cb_rulare(self, msg):
        """A run starts: build the intruders it needs.

        A mission announces its number and gets every task of that scenario. A step
        run on its own (./2_pas.sh) announces a run with no mission number: it gets
        the first task of misiune_pas alone, entering at once, which is the single
        intruder the step of P2 measured. Without this the step waits for a person
        who never comes and refuses on its precondition.
        """
        super()._cb_rulare(msg)            # failure timer of the kit
        d = json.loads(msg.data)
        with open(self.g('scenarii'), encoding='utf-8') as f:
            lista = json.load(f)['misiuni']
        singur = 'misiune' not in d
        numar = int(self.g('misiune_pas')) if singur else int(d['misiune'])
        sc = lista[(numar - 1) % len(lista)]
        sarcini = sc['sarcini']
        if singur:
            # One person, from the first second: the step measures one interception, and
            # its precondition only waits 20 s for somebody to be inside the fence.
            sarcini = [dict(sarcini[0], alarma_s=0)]
        self.intrusi = {}
        for spec in sarcini:
            self.intrusi[spec['id']] = Intrus(spec, self.ruta(spec),
                                              float(spec.get('viteza', self.g('viteza'))),
                                              (self.layout.fence_min, self.layout.fence_max))
        self.t0 = self.now()
        self.t_last = self.now()
        self.track_pos = {}
        self.escorta = {}
        cine = 'pasul singur' if singur else f'misiunea {numar}'
        self.get_logger().info(f'{cine} ({sc.get("nume", "")}): ' +
                               ', '.join(f'{i.id} prin bresa {i.bresa} la {i.alarma_s:.0f} s, '
                                         f'{i.length:.0f} m la {i.speed} m/s' for i in self.intrusi.values()))

    def ruta(self, spec):
        """A* route from the breach of the intruder to the depot, planned once per variant."""
        bresa, ruta = spec.get('bresa', 'north'), spec.get('ruta', 'west')
        cheie = (bresa, ruta)
        if cheie not in self.rute:
            sp = self.layout.intruder_spawns
            start = sp[f'{bresa}_breach']
            br = self.layout.breach_by_name(bresa)
            c = br.center(self.layout.fence_min, self.layout.fence_max)
            inside = ((c[0], self.layout.fence_max[1] - 2.0) if bresa == 'north'
                      else (self.layout.fence_min[0] + 2.0, c[1]))
            puncte = [start, inside]
            via = sp.get(f'{bresa}_route_{ruta}')
            if via is not None:
                puncte.append(via)
            puncte.append(self.target)
            self.rute[cheie] = plan_route(self.planner, puncte)
        return self.rute[cheie]

    # -- events -------------------------------------------------------------
    def on_tracks(self, msg):
        self.track_pos = {int(t.id): (t.position.x, t.position.y) for t in msg.tracks}

    def on_neutralize(self, msg):
        """A track was handed over to the personnel: the intruder behind it is in custody."""
        poz = self.track_pos.get(int(msg.data))
        candidati = [i for i in self.intrusi.values() if i.state in VISIBLE]
        if not candidati:
            return
        i = (min(candidati, key=lambda x: math.dist(x.pos, poz)) if poz
             else min(candidati, key=self.distanta_robot))
        self.set_state(i, CUSTODIE)

    def pe_escorta(self, nume, cine):
        """Who is walking this person, from the soldier himself.

        'cell' is believed only about somebody already in custody. A soldier left over
        from the mission before keeps reporting the man he was walking, and the intruder
        of this mission carries the same id: without this he would be put in the cell
        without anyone ever having taken him over, and the mission would read a custody
        chain that nobody walked.
        """
        i = self.intrusi.get(nume)
        if i is None or (cine == 'cell' and i.state != CUSTODIE):
            return
        self.escorta[nume] = cine

    def on_predare(self, msg):
        """The mission says which intruder it handed over (the id, when it knows it)."""
        i = self.intrusi.get(msg.data.strip())
        if i is not None and i.state in VISIBLE:
            self.set_state(i, CUSTODIE)

    def on_alert(self, msg):
        """Loudspeaker warning of a UGV: the intruder it is aimed at stops (P1, on_warning stop)."""
        if msg.type != Alert.TYPE_ROBOT_WARNING:
            return
        pos = (msg.position.x, msg.position.y)
        robot = msg.source.split('/')[-1].replace('-', '').lower()      # ugv/LUP-2 -> lup2
        p = self.robot_pos.get(robot)
        for i in self.intrusi.values():
            if i.state != 'walking' or math.dist(i.pos, pos) > self.g('warn_radius'):
                continue
            if p is not None and math.dist(p, i.pos) <= self.g('robot_radius'):
                i.t_contact = self.timp()
                i.marja = i.ramas_m() / i.speed      # true margin of the block, for the evaluation
                self.set_state(i, 'stopped')

    # -- periodic -----------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def timp(self):
        return self.now() - self.t0 if self.t0 is not None else 0.0

    def set_state(self, i, state):
        if state != i.state:
            self.get_logger().warn(f'{i.id}: {i.state} -> {state} la ({i.pos[0]:.1f}, {i.pos[1]:.1f})')
            i.state = state

    def distanta_robot(self, i):
        return min((math.dist(p, i.pos) for p in self.robot_pos.values()), default=math.inf)

    def blocat(self, i):
        """A UGV stands within stop_radius ahead of him: he cannot walk through it."""
        nxt = i.point_at(i.s + 0.5)
        hx, hy = nxt[0] - i.pos[0], nxt[1] - i.pos[1]
        for p in self.robot_pos.values():
            dx, dy = p[0] - i.pos[0], p[1] - i.pos[1]
            if math.hypot(dx, dy) < self.g('stop_radius') and dx * hx + dy * hy > 0.0:
                return True
        return False

    def on_sealed(self, msg):
        """The reinforcement team reports which breaches it has sealed."""
        try:
            fixate = set(json.loads(msg.data))
        except ValueError:
            return
        for n in sorted(fixate - self.brese_fixate):
            self.get_logger().warn(f'bresa {n} a fost fixata: cine nu a intrat deja pe ea nu mai intra')
        self.brese_fixate = fixate

    def limita_m(self, i):
        """How far along his route he may still walk (walk_limit, tested in the package)."""
        return walk_limit(i.length, i.s, i.s_gard, self.brese_fixate, i.bresa)

    def aplica_esecul(self):
        """The injected failure hits the intruder a UGV is dealing with: he hides."""
        vizibili = [i for i in self.intrusi.values() if i.state in VISIBLE]
        if not vizibili:
            return
        i = min(vizibili, key=self.distanta_robot)
        self.get_logger().warn(f'ESEC INJECTAT: {i.id} se ascunde')
        self.set_state(i, 'hidden')

    def publica(self):
        if self.t0 is None:
            return
        now = self.now()
        dt = max(0.0, now - self.t_last)
        self.t_last = now
        t = self.timp()
        if self.in_esec and not any(i.state == 'hidden' for i in self.intrusi.values()):
            self.aplica_esecul()
        if not self.in_esec:
            for i in self.intrusi.values():
                if i.state == 'hidden':
                    self.set_state(i, 'walking')      # recovered: he is seen again
        for i in self.intrusi.values():
            if i.state == 'waiting' and t >= i.alarma_s:
                self.set_state(i, 'walking')
            if i.state == 'walking':
                limita = self.limita_m(i)         # i.length unless his breach was sealed
                if limita < i.length and i.s >= limita - 1e-6:
                    self.set_state(i, 'blocked')  # at the sealed breach: he cannot get in
                elif not self.blocat(i):
                    i.s = min(limita, i.s + i.speed * dt)
                    i.pos = i.point_at(i.s)
                    if math.dist(i.pos, self.target) <= self.g('target_radius'):
                        i.t_obiectiv = t
                        self.set_state(i, 'at_objective')
            if i.state == CUSTODIE:
                self.mers_cu_escorta(i)
        stamp = self.get_clock().now().to_msg()
        self.publica_detectii(stamp)
        self.publica_actorii()
        self.publica_adevarul(t)
        self.publica_marcaje(stamp)

    def mers_cu_escorta(self, i):
        """A person in custody walks where his escort walks, and stays in the detention
        building once that soldier reports him in the cell.

        Nothing of the measured behaviour changes before the hand-over: he is out of
        VISIBLE, so he is not detected from the moment the UGV hands him over, exactly as
        when he used to be taken out of the simulation there. What changes is that the
        soldier now has somebody to walk to the cell, which is what closes the custody
        chain the mission reads on /perimeter/custody.
        """
        cine = self.escorta.get(i.id, '')
        if cine == 'cell':
            self.set_state(i, 'removed')
            return
        p = self.soldat_pos.get(cine)
        if p is not None:
            i.pos = p

    def publica_actorii(self):
        """Where each person is and what he is doing, for the soldier controller."""
        for i in self.intrusi.values():
            pub = self.actor_pub.get(i.id)
            if pub is None:
                continue
            poza = Pose()
            poza.position.x, poza.position.y = i.pos
            poza.orientation.w = 1.0
            pub[0].publish(poza)
            pub[1].publish(String(data=STARE_ACTOR.get(i.state, i.state)))

    def publica_detectii(self, stamp):
        out = DetectionArray()
        out.header.stamp, out.header.frame_id = stamp, 'map'
        for i in self.intrusi.values():
            if i.state not in VISIBLE:
                continue
            d = Detection()
            d.position.x = i.pos[0] + self.rng.gauss(0.0, self.g('noise'))
            d.position.y = i.pos[1] + self.rng.gauss(0.0, self.g('noise'))
            d.width, d.points, d.source = 0.5, 12, 'emulated'
            d.range = self.distanta_robot(i) if self.robot_pos else 0.0
            out.detections.append(d)
        self.det_pub.publish(out)

    def publica_adevarul(self, t):
        """True state of every intruder. Read only by the evaluation of the mission."""
        self.truth_pub.publish(String(data=json.dumps({
            i.id: dict(x=round(i.pos[0], 2), y=round(i.pos[1], 2), stare=i.state,
                       bresa=i.bresa, alarma_s=i.alarma_s,
                       d_obiectiv_m=round(i.ramas_m(), 2),
                       t_obiectiv_s=round(i.t_obiectiv_s(), 1) if math.isfinite(i.t_obiectiv_s()) else -1.0,
                       t_contact_s=round(i.t_contact, 1) if i.t_contact is not None else -1.0,
                       t_la_obiectiv_s=round(i.t_obiectiv, 1) if i.t_obiectiv is not None else -1.0,
                       marja_s=round(i.marja, 1) if i.marja is not None else -60.0,
                       t_misiune_s=round(t, 1))
            for i in self.intrusi.values()})))

    def publica_marcaje(self, stamp):
        markers = []
        for k, i in enumerate(self.intrusi.values()):
            body, label = Marker(), Marker()
            for m, j in ((body, 2 * k), (label, 2 * k + 1)):
                m.header.stamp, m.header.frame_id = stamp, 'map'
                m.ns, m.id = 'emulated_intruders', j
                m.action = Marker.ADD if i.state not in ('waiting', 'removed') else Marker.DELETE
                m.pose.position.x, m.pose.position.y = i.pos
                m.pose.orientation.w = 1.0
            body.type = Marker.CYLINDER
            body.pose.position.z = 0.9
            body.scale.x = body.scale.y = 0.5
            body.scale.z = 1.8
            rgba = ((0.5, 0.5, 0.5, 0.5) if i.state == 'hidden' else
                    (0.1, 0.3, 0.9, 0.8) if i.state == CUSTODIE else   # held, walking to the cell
                    (0.9, 0.1, 0.1, 0.8))
            body.color.r, body.color.g, body.color.b, body.color.a = rgba
            label.type = Marker.TEXT_VIEW_FACING
            label.pose.position.z = 2.3
            label.scale.z = 0.5
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f'{i.id} ({i.state})'
            markers += [body, label]
        self.marker_pub.publish(MarkerArray(markers=markers))


if __name__ == '__main__':
    try:
        ruleaza(Emulator)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                     # the script that started us is shutting the node down
    except Exception as e:
        # The run is over and written by now: the step script tears the context down while
        # spin() is still in the wait set, and spin then raises. Anything else is a real error.
        if 'context is not valid' not in str(e):
            raise
