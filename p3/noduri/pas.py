#!/usr/bin/env python3
"""SAII4.0 P3 - measured step: step 5 of the P1 mission, "Intercept".

The step of P2, unchanged in its contract. Two things are different in a
mission (search for "P3:" below):
  1. the target is the incident of the current task (self.sarcina), with the
     track the mission bound to it and the UGV the decision chose, instead of
     "the first hostile track" the step found itself;
  2. pregateste() no longer closes the previous incident: the state at the
     start is the mission's job (pregateste_misiunea).
The step still runs on its own, as at P2: ./2_pas.sh 2 takes the first hostile
track and lets the allocator choose the UGV.

FOB-3, two UGVs (LUP-2, LUP-3) with Nav2 in Gazebo, the real decision nodes of
the project (tracker, IFF, interceptor_allocator in contain mode) and
emulated intruders with emulated detection (noduri/emulator.py).

The P1 contract of step 5, as code:
  preconditie()  the target is HOSTILE (or ALERT) and inside the fence; both UGVs
                 localized (AMCL publishes map -> lupN/odom), radio link up (fresh
                 transponder fixes, role not SAFE), allocator alive (fresh roles)
  executa()      the request: interception mode (predictive or naive) on /c2/mode
                 and, in a mission, the tasking of the C2 on /c2/tasking
                 ("ENGAGE T<track> <ugv>"): the incident and the UGV the
                 decision chose. The allocator then assigns the roles and sends
                 the Nav2 goals (/lupN/navigate_to_pose), recomputed every 0.3 s.
                 On the way: ends on target lost, intruder at the depot, radio
                 link lost, or the maximum time (2 x ETA, 25 to 60 s)
  verifica()     own check, on the TRUE positions (Gazebo ground truth for the
                 UGVs, script position for the intruder; never used by the
                 decision nodes): the UGV is within 3 m of the intruder, inside the
                 45 deg cone towards his way to the depot, closer to the depot than
                 him (driving distance), at least 1.5 m from him, stopped
                 (confirmed from /lupN/odom), and the depot stayed guarded (a UGV
                 in the GUARD role) during the step. In the failure scenario: the reaction is measured
                 (track LOST, search role, depot guarded)
  pregateste()   P3: in a mission, nothing (the mission prepares the start state).
                 Run on its own it closes the previous incident, as at P2:
                 the hand-over is emulated (the track is neutralized), lost
                 tracks are closed by the operator ("CLOSE <id>"), and it waits
                 until both UGVs are back on patrol with no threat left. Not measured
  stare_sigura() the safe state of the contract is checked, not assumed: the depot
                 is guarded and no UGV is closer than 1.5 m to the intruder
"""
import json
import math

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import Pose
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String, UInt32
from tf2_msgs.msg import TFMessage

from perimeter_defense.core.contain import heading_point, in_block_position
from perimeter_defense.core.geodesic import GeodesicGrid
from perimeter_defense_msgs.msg import RoleAssignment, Track, TrackArray, Transponder
from perimeter_defense_world.geometry import load_layout
from saii4 import PasMasurat, Rezultat, ruleaza
from urmarire import Asezare

R = RoleAssignment
ENGAGED = (R.INTERCEPT, R.WARN, R.CONTACT)
ROLE_NAMES = {v: k for k, v in vars(R).items() if k.isupper() and isinstance(v, int)}
THREAT = (Track.STATE_ALERT, Track.STATE_TRACKED, Track.STATE_LOST)
# Nobody the step has to deal with any more: not in yet, or already taken over by the
# personnel ('custody' while a soldier walks him to the cell, 'removed' once he is in it).
PLECAT = ('waiting', 'custody', 'removed')


def callsign(robot):
    """lup2 -> LUP-2"""
    head = robot.rstrip('0123456789')
    return f'{head.upper()}-{robot[len(head):]}'


class Pas(PasMasurat):
    NUME = 'interceptare'
    COLOANE_PROPRII = ['intrus', 'mod', 'robot', 'cerut', 'paza', 'tinta', 'eta_s', 'timp_max_s', 'contact_s',
                       'marja_s', 'dist_intrus_m', 'intrus_depozit_m', 'min_intrus_depozit_m', 'in_con',
                       'oprit', 'oprire_s', 'paza_ok', 'pierdut_s', 'cautare_s', 'roluri']

    def configureaza(self):
        p = self.declare_parameter
        p('robots', ['lup2', 'lup3'])
        p('mod', 'predictive')            # request parameter: predictive or naive
        p('contact_m', 3.0)               # success: at most this far from the intruder
        p('min_m', 1.5)                   # never closer than this to a person
        p('con_grd', 45.0)                # half angle of the blocking cone
        p('depozit_alerta_m', 2.0)        # intruder this close to the depot entrance: objective compromised
        p('viteza_intrus', 1.3)           # m/s, walking speed of the scripted intruder (emulator walk_speed)
        p('timp_max_s', 60.0)             # upper bound of the maximum time
        p('timp_min_s', 25.0)             # lower bound: the ETA of a nearby UGV is a few seconds, and
                                          #   the block point is on the way the intruder is predicted
                                          #   to walk -- one who takes the long way round the east
                                          #   makes the UGV reposition once his real path is seen
        p('vechime_max_s', 1.0)           # s, older data is not the current state
        p('asteptare_tinta_s', 20.0)      # precondition: wait this long for a hostile target
        p('asteptare_alocare_s', 15.0)    # request: a UGV must be engaged within this time. The
                                          #   UGV of a second incident is often the one that has
                                          #   just handed the first intruder over, and it answers
                                          #   only once it is back on patrol.
        p('asteptare_cautare_s', 15.0)    # failure: time allowed for the search role after LOST
        p('pregatire_s', 150.0)           # preparation: time to get both UGVs back on patrol
        p('prag_oprire', 0.05)            # m/s, stopped
        g = self.g
        self.robots = list(g('robots'))
        layout = load_layout()
        self.depot = layout.objective_target
        self.fence = (layout.fence_min, layout.fence_max)

        self.roles = {}                   # robot -> (role, track_id, eta, goal, t)
        self.tracks = {}                  # id -> Track
        self.t_tracks = None
        self.fix_t = {}                   # callsign -> t of the last transponder fix
        self.truth = {}                   # robot -> (x, y) true position
        self.truth_t = {}
        self.intrusi = {}                 # id -> (x, y, state), the truth of the emulator
        self.intruder = None              # true position of the intruder of this task
        self.intruder_t = None
        self.intruder_state = ''
        self.target = None                # track the step is about
        self.t_hidden = None              # moment the intruder hid (failure)
        self.seen_ids = set()
        self.engaged = None               # robot whose odometry feeds oprire_confirmata()
        self.target = None
        self.t_hostile = None
        self.t_lost = None
        self.guard_seen = None            # the UGV seen guarding the depot during the step
        self.guard_missing = 0.0          # s without any guard during the step
        self.t_exec = None                # start of executa(), for the role log
        self.role_log = []                # role changes during the step: (s, robot, role)
        self.amcl_t = {}                  # robot -> t of the last map -> robot/odom from AMCL
        self.min_depot = float('inf')     # m, closest the intruder came to the depot entrance
        self.grid = None
        self.tree = None
        self.field = None

        self.create_subscription(RoleAssignment, '/fleet/roles', self.on_role, 20)
        self.create_subscription(TrackArray, '/threats/tracks', self.on_tracks, 10)
        self.create_subscription(Transponder, '/fleet/transponders', self.on_fix, 50)
        self.create_subscription(String, '/sim/emulated/intrusi', self.on_adevar, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        for r in self.robots:
            self.create_subscription(Pose, f'/sim/ground_truth/{r}/pose',
                                     lambda m, r=r: self.on_truth(r, m), 10)
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.on_odom(r, m), 10)
        self.mode_pub = self.create_publisher(String, '/c2/mode', 10)
        # P3: the tasking of the C2, the decision of the mission (incident and UGV).
        self.tasking_pub = self.create_publisher(String, '/c2/tasking', 10)
        self.ack_pub = self.create_publisher(String, '/c2/ack', 10)
        self.neutralize_pub = self.create_publisher(UInt32, '/threats/neutralize', 10)
        # Localization: AMCL publishes map -> lupN/odom. Read from /tf directly, without a
        # tf2 buffer (a buffer warns TF_OLD_DATA on every frame after a simulation restart).
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)

    def g(self, name):
        return self.get_parameter(name).value

    # -- inputs -------------------------------------------------------------
    def on_role(self, m):
        old = self.roles.get(m.robot)
        self.roles[m.robot] = (m.role, int(m.track_id), m.eta, (m.goal.x, m.goal.y), self.secunde())
        if self.t_exec is not None and (old is None or old[0] != m.role):
            self.role_log.append((round(self.secunde() - self.t_exec, 1), m.robot,
                                  ROLE_NAMES.get(m.role, str(m.role))))

    def on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id.endswith('/odom'):
                self.amcl_t[t.child_frame_id[:-len('/odom')]] = self.secunde()

    def on_tracks(self, m):
        self.tracks = {int(t.id): t for t in m.tracks}
        self.t_tracks = self.secunde()
        self.seen_ids |= set(self.tracks)

    def on_fix(self, m):
        self.fix_t[m.id] = self.secunde()

    def on_truth(self, r, m):
        self.truth[r] = (m.position.x, m.position.y)
        self.truth_t[r] = self.secunde()

    def on_odom(self, r, m):
        if r == self.engaged:
            self._cb_odom(m)              # speed for oprire_confirmata() of the kit

    def on_adevar(self, m):
        """Where every intruder of the scenario is, from the emulator. A mission has several of
        them walking at the same time, so the step follows the one of its own task."""
        try:
            date = json.loads(m.data)
        except ValueError:
            return
        self.intrusi = {k: (v['x'], v['y'], v['stare']) for k, v in date.items()
                        if isinstance(v, dict) and 'x' in v}
        cine = self.intrus_curent()
        if cine is None:
            return
        x, y, stare = self.intrusi[cine]
        self.intruder, self.intruder_t = (x, y), self.secunde()
        if stare == 'hidden' and self.intruder_state != 'hidden':
            self.t_hidden = self.secunde()
        self.intruder_state = stare

    def intrus_curent(self):
        """The intruder the step is about: the one named by the task; on its own (outside a
        mission) the one walking closest to the target track."""
        if self.sarcina and self.sarcina.get('id') in self.intrusi:
            return self.sarcina['id']
        vii = {k: v for k, v in self.intrusi.items() if v[2] not in PLECAT}
        if not vii:
            return None
        t = self.tracks.get(self.target)
        if t is not None:
            aici = (t.position.x, t.position.y)
            return min(vii, key=lambda k: math.dist(aici, vii[k][:2]))
        return sorted(vii)[0]

    def on_map(self, m):
        info = m.info
        occ = np.asarray(m.data, dtype=np.int16).reshape(info.height, info.width) > 50
        # A person needs less room than a UGV: 0.3 m.
        self.grid = GeodesicGrid(occ, info.resolution, (info.origin.position.x, info.origin.position.y),
                                 inflation=0.3, bounds=self.fence)
        self.tree = self.grid.path_tree(self.depot)
        if self.tree is not None:
            self.field = self.tree[0].reshape(self.grid.rows, self.grid.cols)

    # -- helpers ------------------------------------------------------------
    def role(self, r):
        """(role, track) of robot r, or None if the last message is old (state unknown)."""
        v = self.roles.get(r)
        return (v[0], v[1]) if v and self.proaspat(v[4], 2.0) else None

    def old_tracks(self):
        """Tracks of the previous incident still kept by the tracker (a neutralized track stays
        10 s; a new intruder walking past it would be merged into it), robots excluded."""
        return sorted(i for i, t in self.tracks.items() if t.classification != Track.CLASS_FRIEND)

    def threats(self):
        if not self.proaspat(self.t_tracks, self.g('vechime_max_s')):
            return {}
        lo, hi = self.fence
        return {i: t for i, t in self.tracks.items() if t.state in THREAT
                and t.classification != Track.CLASS_FRIEND
                and lo[0] < t.position.x < hi[0] and lo[1] < t.position.y < hi[1]}

    def fresh_truth(self, r):
        return self.truth.get(r) if self.proaspat(self.truth_t.get(r), self.g('vechime_max_s')) else None

    def fresh_intruder(self):
        return self.intruder if self.proaspat(self.intruder_t, self.g('vechime_max_s')) else None

    def guard(self, engaged=None):
        """A UGV (other than `engaged`) that guards the depot (role GUARD), or None."""
        for r in self.robots:
            if r != engaged and (self.role(r) or (None,))[0] == R.GUARD:
                return r
        return None

    def engaged_robot(self, target=None):
        for r in self.robots:
            v = self.role(r)
            if v and v[0] in ENGAGED and (target is None or v[1] == target):
                return r
        return None

    def localized(self, r):
        return self.proaspat(self.amcl_t.get(r), 3.0)

    def block_check(self, r):
        """(in position, distance to the intruder, in cone, intruder-depot m) on true positions."""
        me, him = self.fresh_truth(r), self.fresh_intruder()
        if me is None or him is None or self.tree is None:
            return False, float('nan'), False, float('nan')
        path = self.grid.path_to_goal(self.tree, him)
        path = [him] + path[1:] if len(path) >= 2 else [him, self.depot]
        ahead = heading_point(path, self.g('contact_m'))
        d = math.dist(me, him)
        cone = in_block_position(me, him, ahead, self.g('contact_m'), self.g('con_grd'))
        d_me, d_him = self.grid.lookup(self.field, me), self.grid.lookup(self.field, him)
        ok = cone and d_me < d_him and d >= self.g('min_m') - 0.3   # 0.3 m: Nav2 goal tolerance
        return ok, d, cone, d_him

    # -- the contract ---------------------------------------------------------
    # -- P3: the target of the step ------------------------------------------
    def ceruta(self):
        """(track, ugv) of the current task, or (None, None) when the step runs on its own."""
        if not self.sarcina:
            return None, None
        return self.sarcina.get('track') or None, self.sarcina.get('robot') or None

    def pregateste(self):
        self.engaged, self.t_hidden, self.t_lost = None, None, None
        self.guard_seen, self.guard_missing, self.min_depot = None, 0.0, float('inf')
        self.t_exec, self.role_log = None, []
        if self.in_misiune:
            return True              # P3: the start state of a mission is prepared by the mission
        # End of the previous incident (not measured): the personnel took the intruder
        # over (step 7, emulated: track neutralized) and the operator closed the lost tracks.
        for i, t in self.tracks.items():
            if t.state in THREAT and t.classification != Track.CLASS_FRIEND:
                self.neutralize_pub.publish(UInt32(data=i))
        for i in sorted(self.seen_ids):
            self.ack_pub.publish(String(data=f'CLOSE {i}'))
        self.seen_ids.clear()

        closed = {}

        def close_leftovers():
            # A lost track of an earlier run (also of an earlier process) keeps a UGV on
            # SEARCH / GUARD until the operator closes it: close the id the role carries.
            for r in self.robots:
                v = self.role(r)
                if v and v[0] in (R.SEARCH, R.GUARD) and v[1] and \
                        self.secunde() - closed.get(v[1], -1e9) > 1.0:
                    closed[v[1]] = self.secunde()
                    self.ack_pub.publish(String(data=f'CLOSE {v[1]}'))

        def ready():
            close_leftovers()
            roles = [self.role(r) for r in self.robots]
            return (self.tree is not None and self.proaspat(self.t_tracks, 2.0) and not self.old_tracks()
                    and all(v is not None and v[0] == R.PATROL for v in roles)
                    and all(self.proaspat(self.fix_t.get(callsign(r)), 3.0) for r in self.robots))
        if self.asteapta_conditie(ready, self.g('pregatire_s'), timp_real_max_s=5 * self.g('pregatire_s')):
            self.asteapta(1.0)
            return True
        missing = [r for r in self.robots if (self.role(r) or (None,))[0] != R.PATROL]
        nofix = [r for r in self.robots if not self.proaspat(self.fix_t.get(callsign(r)), 3.0)]
        why = (f'no radio fix: {nofix}' if nofix
               else 'no map' if self.tree is None else 'no /threats/tracks (tracker not running?)'
               if not self.proaspat(self.t_tracks, 2.0) else f'tracks left: {self.old_tracks()}'
               if self.old_tracks() else f'not on patrol: {missing}')
        return Rezultat('ESUAT', f'start state not reached: {why}')

    def preconditie(self):
        for r in self.robots:
            v = self.role(r)
            if v is None:
                return False, f'{r}: no recent role (allocator not running?)'
            if v[0] == R.SAFE:
                return False, f'{r}: in the safe state (radio link lost)'
            if not self.proaspat(self.fix_t.get(callsign(r)), 3.0):
                return False, f'{r}: no radio fix for 3 s'
            if not self.localized(r):
                return False, f'{r}: not localized (no map -> {r}/odom from AMCL for 3 s)'
        self.target = None
        cerut, ugv = self.ceruta()
        self.proprii.update(intrus=self.sarcina.get('id', '') if self.sarcina else '', cerut=ugv or '')
        if cerut is not None:
            # P3: the target is the incident of the task, not whichever threat is found first.
            def al_sarcinii():
                nonlocal cerut
                # Read again every time: the tracker may merge the track into the alert that
                # announced him while the step waits, and the mission then renames the task.
                cerut = self.ceruta()[0] or cerut
                t = self.threats().get(cerut)
                if t is None:
                    return False
                self.target = cerut
                return t.state == Track.STATE_ALERT or t.classification == Track.CLASS_HOSTILE
            if not self.asteapta_conditie(al_sarcinii, self.g('asteptare_tinta_s')):
                return False, (f'track T{cerut} of the task is not a hostile target inside the fence '
                               f'in {self.g("asteptare_tinta_s")} s')
            self.t_hostile = self.secunde()
            return True, ''

        def hostile():
            for i, t in self.threats().items():
                if t.state == Track.STATE_ALERT or t.classification == Track.CLASS_HOSTILE:
                    self.target = i
                    return True
            return False
        if not self.asteapta_conditie(hostile, self.g('asteptare_tinta_s')):
            return False, f'no hostile target inside the fence in {self.g("asteptare_tinta_s")} s'
        self.t_hostile = self.secunde()
        return True, ''

    def executa(self):
        mode = self.g('mod')
        self.mode_pub.publish(String(data=mode))         # the request: interception mode for the target
        cerut, ugv = self.ceruta()
        self.proprii.update(mod=mode, tinta=self.target, cerut=ugv or '')
        if cerut is not None:
            # P3: the C2 tasking carries the decision of the mission; the allocator keeps the
            # objective guarded with the other UGV and sends the Nav2 goals as before.
            self.tasking_pub.publish(String(data=f'ENGAGE T{cerut} {ugv or ""}'.strip()))
        want = cerut if cerut is not None else None
        if not self.asteapta_conditie(lambda: self.engaged_robot(want) is not None,
                                      self.g('asteptare_alocare_s')):
            return Rezultat('RESPINS', f'no UGV engaged within {self.g("asteptare_alocare_s")} s '
                                       f'(roles: {self.roluri_acum()})')
        r = self.engaged_robot(want)
        if ugv and r != ugv:
            self.get_logger().warn(f'tasking asked for {ugv}, the allocator engaged {r}')
        self.t_exec = self.secunde()
        self.role_log = [(0.0, o, ROLE_NAMES.get((self.role(o) or (-1,))[0], '?')) for o in self.robots]
        self.engaged, self.viteza, self.t_viteza = r, None, None
        eta = self.roles[r][2]
        t_max = min(self.g('timp_max_s'), max(self.g('timp_min_s'), 2.0 * eta))
        self.proprii.update(robot=r, eta_s=round(eta, 1), timp_max_s=round(t_max, 1),
                            tinta=self.roles[r][1])
        self.get_logger().info(f'{r} engaged on T{self.roles[r][1]}, ETA {eta:.1f} s, maximum time {t_max:.0f} s')
        t0 = self.secunde()
        last = t0
        repetat = t0
        asezare = Asezare()
        while self.secunde() - t0 <= t_max:
            self.asteapta(0.1)
            now = self.secunde()
            if cerut is not None and now - repetat >= 1.0:
                # The order stands while the incident lasts. Without repeating it, anything
                # that drops the tasking (a track the allocator loses for a tick) hands the
                # ranking back to the fleet, and it traded the engagement of a UGV that was
                # already holding contact with the intruder.
                repetat = now
                self.tasking_pub.publish(String(data=f'ENGAGE T{cerut} {ugv or ""}'.strip()))
            g = self.guard()                              # any UGV on GUARD: the depot is guarded
            if g:
                if self.guard_seen is None:
                    self.guard_seen = g                   # the UGV that took the guard
            elif now - t0 > 3.0:                          # 3 s for the roles to settle
                self.guard_missing += now - last
            last = now
            him = self.fresh_intruder()
            if him is not None:
                self.min_depot = min(self.min_depot, math.dist(him, self.depot))
            other = self.engaged_robot(self.proprii['tinta'])
            if other and other != r:
                # The allocator handed the target over (the other UGV got there sooner):
                # the step follows the UGV engaged now, the role log records the handover.
                self.get_logger().info(f'target T{self.proprii["tinta"]} handed over: {r} -> {other}')
                r = self.engaged = other
                self.viteza, self.t_viteza, asezare = None, None, Asezare()
                self.proprii['robot'] = r
            why = self.cancel_reason(r)
            if why:
                return Rezultat(why[0], why[1])
            # In position on the true positions, and the allocator agrees (WARN / CONTACT:
            # it warns the intruder and keeps the minimum distance from here on).
            # A hidden intruder (failure) is not blocked, even if a UGV happens to stand next
            # to his hiding place while the track is still predicted (LOST comes after 1.5 s).
            # P3: and it holds it: stopped there, both at the same moment. Until then the intruder
            # walks on, and the step used to end at the first instant in position, check again
            # after the stop, and give up with 20 s left if he had taken one more step.
            in_pozitie, _, _, d_him = self.block_check(r)
            in_pozitie = in_pozitie and self.t_hidden is None and \
                (self.role(r) or (None,))[0] in (R.WARN, R.CONTACT)
            oprit = self.proaspat(self.t_viteza, 0.5) and self.viteza <= self.g('prag_oprire')
            if asezare.actualizeaza(in_pozitie, oprit, d_him):
                self.time_margin(asezare.marja)
                return Rezultat('OK', 'in block position')
        # Maximum time: read the positions first (contract): already in position counts.
        if self.t_hidden is None and self.block_check(r)[0]:
            self.time_margin(self.block_check(r)[3])
            return Rezultat('OK', 'maximum time, but in block position')
        return Rezultat('TIMP_DEPASIT', f'not in block position after {t_max:.0f} s')

    def time_margin(self, d_him):
        """Time margin of the block, at the moment the UGV is in the block position: how
        long the intruder would still need, walking along his path, to reach the alert
        zone of the depot entrance. Positive: the UGV was in position before he arrived."""
        if d_him == d_him:                                # not NaN
            self.proprii['marja_s'] = round((d_him - self.g('depozit_alerta_m')) / self.g('viteza_intrus'), 1)

    def cancel_reason(self, r):
        v = self.role(r)
        if v is None:
            return 'NECUNOSCUT', f'no role message from the allocator for {r}'
        if v[0] == R.SAFE:
            return 'LEGATURA_PIERDUTA', f'{r}: radio link lost, safe state'
        if not self.proaspat(self.t_tracks, self.g('vechime_max_s')):
            return 'NECUNOSCUT', 'no /threats/tracks (tracker not running?)'
        tid = self.proprii.get('tinta')
        t = self.tracks.get(tid)
        if t is None or t.state == Track.STATE_LOST or v[0] == R.SEARCH:
            self.t_lost = self.secunde()
            return 'PIERDUT', f'target T{tid} lost (no detection)'
        him = self.fresh_intruder()
        if him is not None and math.dist(him, self.depot) <= self.g('depozit_alerta_m'):
            return 'OBIECTIV_COMPROMIS', 'intruder at the depot entrance'
        return None

    def verifica(self, rez):
        r = self.engaged
        # Who held which role, and when: a UGV called away from the intruder by the
        # allocator shows up here and nowhere else.
        self.proprii['roluri'] = self.roles_text()
        ok, d, cone, d_depot = self.block_check(r) if r else (False, float('nan'), False, float('nan'))
        self.proprii.update(paza=self.guard_seen or '', dist_intrus_m=round(d, 2),
                            intrus_depozit_m=round(d_depot, 2), in_con=cone,
                            min_intrus_depozit_m=round(self.min_depot, 2) if self.min_depot < 1e9 else '',
                            paza_ok=bool(r) and self.guard_seen is not None and self.guard_missing < 1.0)
        if rez.stare == 'PIERDUT':
            return self.reaction_to_loss(r)
        if rez.stare != 'OK':
            return False, round(d, 2), rez.motiv or rez.stare
        self.proprii['contact_s'] = round(self.secunde() - self.t_hostile, 1)
        oprit, oprire = self.oprire_confirmata(prag=self.g('prag_oprire'), timp_max_s=5.0)
        ok, d, cone, d_depot = self.block_check(r)          # again, after the stop, on fresh data
        self.proprii.update(oprit=oprit, oprire_s=oprire, dist_intrus_m=round(d, 2),
                            intrus_depozit_m=round(d_depot, 2), in_con=cone)
        if not oprit:
            return False, round(d, 2), 'in position, but the stop is not confirmed (/odom)'
        if not ok:
            return False, round(d, 2), 'stopped out of the block position (outside the cone, too far or too close)'
        if d < self.g('min_m') - 0.3:
            return False, round(d, 2), f'closer than {self.g("min_m")} m to the intruder'
        if not self.proprii['paza_ok']:
            return False, round(d, 2), (f'depot not guarded for {self.guard_missing:.1f} s during the step '
                                        f'(roles: {self.roles_text()})')
        return True, round(d, 2), 'ok'

    def roluri_acum(self):
        """The role of every UGV right now, for a message that has to say why nobody came."""
        return ', '.join(f'{o} {ROLE_NAMES.get((self.role(o) or (-1,))[0], "?")}' for o in self.robots)

    def roles_text(self):
        return ', '.join(f'{t} s {r} {n}' for t, r, n in self.role_log[:12])

    def reaction_to_loss(self, r):
        """Failure scenario: the reaction of P1 is measured (LOST, search, depot guarded)."""
        lost = round(self.t_lost - self.t_hidden, 2) if self.t_hidden else ''
        t_lost = self.t_lost
        guard_ok = [True]

        def searching():
            if self.guard() is None:
                guard_ok[0] = False
            # The UGV engaged on the target, or the one it was handed over to just
            # before the loss (that one goes straight to SEARCH, never INTERCEPT).
            tid = self.proprii.get('tinta')
            for o in self.robots:
                v = self.role(o)
                if v is not None and v[0] == R.SEARCH and (o == r or v[1] == tid):
                    self.proprii['robot'] = o
                    return True
            return False
        found = self.asteapta_conditie(searching, self.g('asteptare_cautare_s'))
        search = round(self.secunde() - t_lost, 2) if found else ''
        self.proprii.update(pierdut_s=lost, cautare_s=search,
                            paza_ok=self.proprii['paza_ok'] and guard_ok[0])
        cum = (f'LOST {lost} s after the last detection' if lost != ''
               else 'the tracker dropped the target, no failure was injected')
        motiv = (f'target lost: {cum}, '
                 + (f'search {search} s after LOST' if found else
                    f'no search within {self.g("asteptare_cautare_s")} s')
                 + f', depot guarded: {"yes" if self.proprii["paza_ok"] else "NO"}')
        return False, search, motiv

    def stare_sigura(self, motiv):
        # Safe state of the contract (P1): the depot stays guarded, no UGV closer than
        # 1.5 m to a person; the allocator does it, this step checks that it happened.
        self.get_logger().error(f'SAFE STATE required: {motiv}')
        guard = self.guard()
        him = self.fresh_intruder() if self.intruder_state not in PLECAT else None
        close = [r for r in self.robots if him is not None and self.fresh_truth(r) is not None
                 and math.dist(self.fresh_truth(r), him) < self.g('min_m') - 0.3]
        if guard and not close:
            self.get_logger().warn(f'safe state confirmed: depot guarded by {guard}, '
                                   f'no UGV closer than {self.g("min_m")} m to the intruder')
        else:
            self.get_logger().error('safe state NOT confirmed: '
                                    + ('depot not guarded' if not guard else f'too close: {close}'))


if __name__ == '__main__':
    ruleaza(Pas)
