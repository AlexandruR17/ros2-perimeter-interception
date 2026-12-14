#!/usr/bin/env python3
"""SAII4.0 P3 - THE MISSION: the perimeter defence of FOB-3, incident by incident.

The mission of P1, chained end to end. Several people cross the fence during
one mission, at different breaches and at different moments, and all of them
walk towards the ammunition depot at the same time. The UGVs are two, so the
incidents are handled one after another: that is what makes the decision
matter, and it is the decision this mission measures.

  pregateste_misiunea()  both UGVs on patrol, no threat left from the previous
                         mission, radio link up (not measured)
  a task                 one incident: the people who crossed the fence are
                         tracked by the real nodes of the project (tracker,
                         IFF, allocator); the mission binds the task to the
                         track that came in by its breach
  executa_sarcina(s)     two measured steps, in this order:
                           noduri/pas.py          intercept and block him (P2)
                           noduri/pas_predare.py  ask for personnel, a GIR
                                                  comes, the operator confirms,
                                                  the UGV goes back to patrol
  trateaza_esec(s, m)    he hid and the track was lost: the UGV searches, the
                         mission waits for him to be seen again and retries the
                         incident once; if he reached the depot the incident is
                         given up (mission PARTIALA); on a lost radio link the
                         mission stops in the safe state (OPRITA)
  evalueaza()            the measurements of P1: how many were stopped before
                         the depot, how long from the alarm to the contact, and
                         the smallest margin of the mission

THE DECISION (part B): which incident is engaged next, and by which UGV.
  referinta   the fixed rule: the incidents in the order of their alarms
              (FIFO) and the UGV nearest to the intruder. This is the naive
              rule of P1.
  inteligent  the component (level 1, a score with no memory): the incident
              whose margin is smallest, meaning the one that would be lost
              first, served by the UGV that reaches its block position
              soonest; the UGV that is guarding the objective costs extra,
              because the other one would have to drive to the guard point.

The two rules are in noduri/decizie.py, as pure functions with no ROS, so they
can be read and tested on their own. What they are given is estimated, never
true: the position and speed of a person come from the tracker (Kalman filter
over detections with a 0.10 m error), the positions of the UGVs come from
their transponders on the radio channel (about 1 m), and the time a UGV needs
is an estimate over the straight line, with a detour factor - the exact path is
the allocator's job. The true positions are used only by evalueaza(), from the
emulator, as at P2.

Nothing in the contract changes: the decision only proposes. valideaza()
checks the proposal before it is executed, the steps keep their preconditions,
their maximum time and their safe state, and the allocator keeps the objective
guarded with the UGV that is left.

Run:  ./4_misiune.sh 3   ./5_esec_misiune.sh 2   ./6_compara.sh 5
      DECIZIE=inteligent ./4_misiune.sh 3
"""
import json
import math

import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String, UInt32

from perimeter_defense.core.contain import heading_point
from perimeter_defense.core.geodesic import GeodesicGrid
from perimeter_defense_msgs.msg import RoleAssignment, Track, TrackArray, Transponder
from perimeter_defense_world.geometry import load_layout
from saii4 import Misiune, Rezultat, ruleaza

import decizie
from decizie import Amenintare, Ugv
from pas import Pas, callsign
from pas_predare import PasPredare

R = RoleAssignment
THREAT = (Track.STATE_ALERT, Track.STATE_TRACKED, Track.STATE_LOST)
BUSY = (R.HOLD, R.ESCORT, R.SAFE)


class MisiuneFOB3(Misiune):
    NUME = 'aparare_perimetru'
    COLOANE_PROPRII = ['intrusi', 'opriti', 'la_obiectiv', 'contact_mediu_s', 'contact_max_s',
                       'marja_min_s', 'distanta_m', 'decizii_fara_estimare']
    REINCERCARI_MAX = 1

    def configureaza(self):
        p = self.declare_parameter
        p('robots', ['lup2', 'lup3'])
        p('viteza_presupusa', 0.4)        # m/s, floor under the speed the tracker measures: a
                                          #   track that is standing still would otherwise have an
                                          #   endless margin. Low enough that the difference
                                          #   between a slow and a hurried intruder, which is what
                                          #   decides who is taken first, is not flattened away.
        p('viteza_planificare', 1.6)      # m/s, assumed UGV speed (the allocator uses the same)
        p('ocol', 1.3)                    # detour factor of the straight line, for the UGV estimate
        p('rotire_s', 2.0)                # s added to the UGV estimate for turning
        p('block_standoff', 2.0)          # m in front of the intruder, as in the allocator
        p('orizont_s', 40.0)              # s, above this margin nobody is in danger
        p('penalizare_paza_s', 6.0)       # s added to the UGV that is guarding the objective
        p('toleranta_marja_s', 3.0)       # s: two margins this close are equally urgent, and
                                          #   between them the oldest alarm goes first
        p('vechime_max_s', 1.5)           # s, older data is not the current state
        p('asteptare_alarma_s', 40.0)     # s to wait for the first track of a mission
        p('fereastra_decizie_s', 5.0)     # s the C2 waits, after the first track, for the other
                                          #   incidents whose alarm has already passed: a choice
                                          #   between incidents is only a choice if it sees them
        p('legare_m', 12.0)               # m, a new track this close to a breach belongs to its task
        p('reluare_s', 45.0)              # s to wait for a lost intruder to be seen again
        p('reluare_m', 10.0)              # m, a new track this close to where the lost one
                                          #   vanished is the same intruder, seen again
        p('pregatire_s', 180.0)           # s to bring both UGVs back to patrol
        self.robots = list(self.g('robots'))
        layout = load_layout()
        self.objective = layout.objective_target
        self.fence = (layout.fence_min, layout.fence_max)
        self.spawns = layout.intruder_spawns

        self.interceptare = self.adauga_pas(Pas)
        self.predare = self.adauga_pas(PasPredare)
        # No activeaza_navigatie() here: Nav2 runs per robot (/lupN/navigate_to_pose), there is no
        # action server in the mission's own namespace, and the mission never drives a robot itself
        # -- it orders the fleet on /c2/tasking and the allocator sends the goals.

        self.tracks, self.t_tracks = {}, None
        self.roles = {}                   # robot -> (role, track, t)
        self.fix = {}                     # callsign -> (position, t)
        self.adevar, self.t_adevar = {}, None     # truth of the emulator, evaluation only
        self.legat = {}                   # task id -> track id
        self.vazute = set()               # tracks already bound or seen
        self.prima = {}                   # track -> position where it was first seen
        self.ultima = {}                  # track -> position where it was seen last. The first
                                          #   tracks can arrive before the first mission is
                                          #   prepared, so both start here as well.
        self.propunere = None             # the last proposal of a rule
        self.fara_estimare = 0
        self.drum = {}                    # robot -> metres driven, from the transponders
        self.grid, self.camp_obiectiv = None, None
        self.arbore_obiectiv = None       # shortest paths of everyone towards the depot
        self.campuri = {}                 # block point -> driving distance to every cell

        self.create_subscription(TrackArray, '/threats/tracks', self.on_tracks, 10)
        self.create_subscription(RoleAssignment, '/fleet/roles', self.on_role, 20)
        self.create_subscription(Transponder, '/fleet/transponders', self.on_fix, 50)
        self.create_subscription(String, '/sim/emulated/intrusi', self.on_adevar, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.ack_pub = self.create_publisher(String, '/c2/ack', 10)
        self.tasking_pub = self.create_publisher(String, '/c2/tasking', 10)
        self.neutralize_pub = self.create_publisher(UInt32, '/threats/neutralize', 10)

    def g(self, nume):
        return self.get_parameter(nume).value

    # -- inputs -------------------------------------------------------------
    def on_tracks(self, m):
        self.tracks = {int(t.id): t for t in m.tracks}
        self.t_tracks = self.secunde()
        for i, t in self.tracks.items():
            # Where each track was first seen. A task is bound to its breach by this and
            # not by where the track stands now: the second incident is often looked at
            # only after the first one is over, and by then its intruder is far from the
            # fence he came through.
            self.prima.setdefault(i, (t.position.x, t.position.y))
            self.ultima[i] = (t.position.x, t.position.y)   # and where it was seen last

    def on_role(self, m):
        self.roles[m.robot] = (m.role, int(m.track_id), self.secunde())

    def on_fix(self, m):
        poz = (m.position.x, m.position.y)
        vechi = self.fix.get(m.id)
        if vechi is not None and m.id in [callsign(r) for r in self.robots]:
            pas = math.dist(vechi[0], poz)
            if pas < 2.0:                 # a jump is a new fix after a gap, not driving
                self.drum[m.id] = self.drum.get(m.id, 0.0) + pas
        self.fix[m.id] = (poz, self.secunde())

    def on_adevar(self, m):
        """True state of the intruders. Read only by evalueaza(), never by a rule."""
        self.adevar = json.loads(m.data)
        self.t_adevar = self.secunde()

    def on_map(self, m):
        info = m.info
        occ = np.asarray(m.data, dtype=np.int16).reshape(info.height, info.width) > 50
        # A person needs less room than a UGV: 0.3 m, as in the measured step.
        self.grid = GeodesicGrid(occ, info.resolution, (info.origin.position.x, info.origin.position.y),
                                 inflation=0.3, bounds=self.fence)
        arbore = self.grid.path_tree(self.objective)
        if arbore is not None:
            self.arbore_obiectiv = arbore
            self.camp_obiectiv = arbore[0].reshape(self.grid.rows, self.grid.cols)
        self.campuri = {}

    # -- the situation, as the mission estimates it ---------------------------
    def pozitia_ugv(self, robot):
        """Position of a UGV as the C2 knows it: its transponder fix on the radio channel."""
        v = self.fix.get(callsign(robot))
        return v[0] if v and self.proaspat(v[1], 3.0) else None

    def amenintari_vii(self):
        if not self.proaspat(self.t_tracks, self.g('vechime_max_s')):
            return {}
        lo, hi = self.fence
        return {i: t for i, t in self.tracks.items()
                if t.state in THREAT and t.classification != Track.CLASS_FRIEND
                and lo[0] < t.position.x < hi[0] and lo[1] < t.position.y < hi[1]}

    def leaga_trackuri(self, ramase):
        """Bind each task to the track that came in by its breach.

        A new track belongs to the task whose breach is nearest to where the track
        was first seen, among the tasks whose alarm has already passed and that are
        not bound yet. Only estimated positions are used, never the truth."""
        libere = [s for s in ramase if not self.legat.get(s['id'])]
        if not libere:
            return
        legate = set(self.legat.values())
        for i, t in sorted(self.amenintari_vii().items()):
            if i in legate or i in self.vazute:
                continue
            poz = self.prima.get(i, (t.position.x, t.position.y))
            candidati = [(math.dist(poz, self.spawns.get(f'{s.get("bresa", "north")}_breach', poz)), s)
                         for s in libere if not self.legat.get(s['id'])]
            candidati = [c for c in candidati if c[0] <= self.g('legare_m')]
            if not candidati:
                continue
            d, s = min(candidati, key=lambda c: (c[0], c[1]['id']))
            self.legat[s['id']] = i
            self.vazute.add(i)
            legate.add(i)
            self.get_logger().info(f'{s["id"]} (bresa {s.get("bresa", "north")}) -> track T{i}, '
                                   f'vazut la {d:.1f} m de bresa')

    def punct_blocare(self, poz):
        """The point block_standoff metres in front of him on the way he will walk.

        On the map, not in a straight line: between the intruder and the depot there are
        buildings, and the place to wait for him is on his path around them."""
        if self.grid is not None and self.arbore_obiectiv is not None:
            cale = self.grid.path_to_goal(self.arbore_obiectiv, poz)
            if len(cale) >= 2:
                return heading_point([poz] + cale[1:], self.g('block_standoff'))
        dx, dy = self.objective[0] - poz[0], self.objective[1] - poz[1]
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return poz
        k = min(1.0, self.g('block_standoff') / d)
        return (poz[0] + dx * k, poz[1] + dy * k)

    def camp_spre(self, tinta):
        """Driving distance from every cell to the block point, computed once per decision."""
        if self.grid is None:
            return None
        cheie = (round(tinta[0], 1), round(tinta[1], 1))
        if cheie not in self.campuri:
            self.campuri[cheie] = self.grid.distances_from(tinta)
        return self.campuri[cheie]

    def t_pana_la_obiectiv(self, t):
        """Estimated seconds until he reaches the depot: driving distance on the map over
        his estimated speed. The distance is exact, the speed and the position are not."""
        poz = (t.position.x, t.position.y)
        d = math.inf
        if self.grid is not None and self.camp_obiectiv is not None:
            d = self.grid.lookup(self.camp_obiectiv, poz)
        if math.isinf(d):
            d = math.dist(poz, self.objective)
        v = max(math.hypot(t.velocity.x, t.velocity.y), self.g('viteza_presupusa'))
        return d / v

    def eta_ugv(self, robot, poz_intrus):
        """Estimated seconds for a UGV to reach the block position in front of him.

        The distance is the one it has to drive on the map, around the buildings, so that
        a UGV standing near the intruder with a hangar between them is not taken for the
        closer one. The speed and the turn are estimates: that is the uncertainty this
        decision carries. Without a map yet, a straight line with a detour factor."""
        me = self.pozitia_ugv(robot)
        if me is None:
            return decizie.NECUNOSCUT
        tinta = self.punct_blocare(poz_intrus)
        camp = self.camp_spre(tinta)
        d = self.grid.lookup(camp, me) if camp is not None else math.inf
        if not math.isfinite(d):
            d = math.dist(me, tinta) * self.g('ocol')
        return d / self.g('viteza_planificare') + self.g('rotire_s')

    def flota(self):
        """The UGVs as the decision sees them: available and who is guarding."""
        out = []
        for r in self.robots:
            v = self.roles.get(r)
            rol = v[0] if v and self.proaspat(v[2], 3.0) else None
            out.append(Ugv(nume=r,
                           disponibil=rol is not None and rol not in BUSY
                           and self.pozitia_ugv(r) is not None,
                           pazeste=rol == R.GUARD))
        return out

    def situatie(self, ramase):
        """Build the list of incidents the rules work on, waiting for the first track.

        Then, for at most fereastra_decizie_s, for the tracks of the other incidents
        already reported or reported within that window: between two incidents reported
        almost together the C2 must see both, otherwise every rule answers with the only
        one it knows and the decision is no decision. The alarm of an incident is known
        (it is the report that opened it); what is waited for is its track, which the
        tracker confirms a second or two later. An incident reported later than the
        window is not waited for.
        """
        def exista():
            self.leaga_trackuri(ramase)
            vii = self.amenintari_vii()
            return any(self.legat.get(s['id']) in vii for s in ramase)
        if not exista():
            self.get_logger().info('astept prima amenintare urmarita ...')
            self.asteapta_conditie(exista, self.g('asteptare_alarma_s'))

        def alarmate():
            self.leaga_trackuri(ramase)
            vii = self.amenintari_vii()
            orizont = self.timp_misiune() + self.g('fereastra_decizie_s')
            return all(self.legat.get(s['id']) in vii for s in ramase
                       if float(s.get('alarma_s', 0.0)) <= orizont)
        if len(ramase) > 1 and not alarmate():
            self.get_logger().info('astept si celelalte incidente deja alarmate ...')
            self.asteapta_conditie(alarmate, self.g('fereastra_decizie_s'))
        self.campuri = {}                 # the UGVs and the intruders have moved
        vii = self.amenintari_vii()
        lista = []
        for s in ramase:
            i = self.legat.get(s['id'], 0)
            t = vii.get(i)
            a = Amenintare(id=s['id'], alarma_s=float(s.get('alarma_s', 0.0)), track=i or 0)
            if t is not None:
                poz = (t.position.x, t.position.y)
                a.urmarit = t.state == Track.STATE_TRACKED
                a.t_obiectiv_s = self.t_pana_la_obiectiv(t)
                for r in self.robots:
                    me = self.pozitia_ugv(r)
                    if me is not None:
                        a.dist_ugv[r] = math.dist(me, poz)
                        a.eta_ugv[r] = self.eta_ugv(r, poz)
            lista.append(a)
        return lista

    def _sarcina(self, ramase, amenintare):
        return next((s for s in ramase if s['id'] == amenintare.id), None)

    # -- the decision (part B) ------------------------------------------------
    def alege_referinta(self, ramase):
        prop = decizie.alege_referinta(self.situatie(ramase), self.flota())
        return self._aplica(prop, ramase)

    def alege_inteligent(self, ramase):
        prop = decizie.alege_scor(self.situatie(ramase), self.flota(),
                                  self.g('orizont_s'), self.g('penalizare_paza_s'),
                                  self.g('toleranta_marja_s'))
        if prop is not None and not prop.estimata:
            self.fara_estimare += 1
        return self._aplica(prop, ramase)

    def _aplica(self, prop, ramase):
        self.propunere = prop
        if prop is None:
            self.get_logger().warn('nicio propunere (niciun UGV disponibil): prima sarcina ramasa')
            return ramase[0]
        s = self._sarcina(ramase, prop.amenintare)
        if s is None:
            return ramase[0]
        s['track'], s['robot'] = prop.amenintare.track, prop.ugv
        self.get_logger().info(f'   decizie: {prop.motiv}')
        return s

    def valideaza(self, propunere, ramase):
        """The contract: the proposal is checked before it is executed."""
        prop = self.propunere
        if prop is None or self._sarcina(ramase, prop.amenintare) is not propunere:
            return False, 'propunerea nu corespunde ultimei decizii'
        ok, motiv = decizie.valideaza(prop, [Amenintare(id=s['id'], alarma_s=0.0,
                                                        track=self.legat.get(s['id'], 0))
                                             for s in ramase], self.flota())
        if not ok:
            return False, motiv
        t = self.amenintari_vii().get(prop.amenintare.track)
        if t is None:
            return False, f'track T{prop.amenintare.track} nu mai este o amenintare in perimetru'
        if t.classification == Track.CLASS_FRIEND:
            return False, f'track T{prop.amenintare.track} este un propriu (IFF)'
        if not prop.estimata:
            return False, 'decizia s-a luat fara estimare proaspata'
        return True, ''

    # -- the mission ----------------------------------------------------------
    def pregateste_misiunea(self):
        self.legat, self.vazute, self.propunere = {}, set(), None
        self.prima, self.ultima = {}, {}
        self.fara_estimare, self.drum = 0, {}
        self.adevar, self.t_adevar = {}, None
        self.tasking_pub.publish(String(data='CLEAR'))
        for i, t in self.tracks.items():          # close the previous incident
            if t.classification == Track.CLASS_FRIEND:
                continue                          # own personnel: their tracks are not incidents
            if t.state in THREAT:
                self.neutralize_pub.publish(UInt32(data=i))
            self.ack_pub.publish(String(data=f'CLOSE {i}'))
        inchise = {}

        def gata():
            for r in self.robots:                 # a lost track keeps a UGV on SEARCH or GUARD
                v = self.roles.get(r)
                if v and v[0] in (R.SEARCH, R.GUARD) and v[1] and \
                        self.secunde() - inchise.get(v[1], -1e9) > 1.0:
                    inchise[v[1]] = self.secunde()
                    self.ack_pub.publish(String(data=f'CLOSE {v[1]}'))
            roluri = [self.roles.get(r) for r in self.robots]
            return (self.grid is not None and self.proaspat(self.t_tracks, 2.0)
                    and not self.amenintari_vii()
                    and all(v is not None and self.proaspat(v[2], 2.0) and v[0] == R.PATROL
                            for v in roluri)
                    and all(self.proaspat((self.fix.get(callsign(r)) or (None, None))[1], 3.0)
                            for r in self.robots))
        if not self.asteapta_conditie(gata, self.g('pregatire_s'),
                                      timp_real_max_s=5 * self.g('pregatire_s')):
            lipsa = [r for r in self.robots
                     if (self.roles.get(r) or (None,))[0] != R.PATROL]
            de_ce = ('lipseste harta' if self.grid is None else
                     'nu vin /threats/tracks (ruleaza urmaritorul?)' if not self.proaspat(self.t_tracks, 2.0)
                     else f'amenintari ramase: {sorted(self.amenintari_vii())}' if self.amenintari_vii()
                     else f'nu sunt in patrulare: {lipsa}')
            return Rezultat('ESUAT', f'starea de inceput nu a fost atinsa: {de_ce}')
        self.repune_emulatoarele()        # a new mission starts without an active failure
        self.asteapta(1.0)
        return True

    def executa_sarcina(self, s):
        """One incident: intercept, then hand over to the personnel."""
        if not self.legat.get(s['id']):
            self.leaga_trackuri([s])
        s['track'] = self.legat.get(s['id'], 0)
        s.setdefault('robot', '')
        if not s['track']:
            return False, f'{s["id"]} nu are un track urmarit'
        rand = self.ruleaza_pas(self.interceptare, s)
        if rand['confirmat'] != 'da':
            return False, rand['motiv']
        rand = self.ruleaza_pas(self.predare, s)
        return rand['confirmat'] == 'da', rand['motiv']

    def inchide_incidentul(self, s):
        """Close a task's track towards the fleet, when the mission gives the incident up.

        Otherwise the intruder stays a live threat: the UGVs keep standing in front of
        him or searching for him, and the next incident finds the objective unguarded
        and no robot free. In the exercise an abandoned incident counts as lost, which
        the evaluation reads from the emulator, not from here."""
        i = self.legat.get(s['id']) or s.get('track')
        if not i:
            return
        self.tasking_pub.publish(String(data='CLEAR'))
        if (self.tracks.get(i) or Track(state=Track.STATE_NEUTRALIZED)).state in THREAT:
            self.neutralize_pub.publish(UInt32(data=int(i)))
        self.ack_pub.publish(String(data=f'CLOSE {int(i)}'))

    def trateaza_esec(self, s, motiv):
        m = (motiv or '').lower()
        if 'radio' in m or 'link' in m or 'safe state' in m:
            return 'opreste'              # the fleet is not whole: stop in the safe state
        if 'at the depot' in m or 'la obiectiv' in m:
            # Matched on the whole phrase: a loss is reported with "depot guarded: yes",
            # and that is the opposite of the objective being compromised.
            self.inchide_incidentul(s)
            return 'renunta'              # he reached the depot: the incident is lost
        if 'lost' in m or 'pierdut' in m:
            # Recovery: the UGV searches his last position, the mission waits for him to
            # be seen again and gives the incident one more try with the new track.
            self.get_logger().warn(f'recuperare: {s["id"]} a disparut, astept sa fie vazut din nou')
            self.repune_emulatoarele()
            vechi = self.legat.pop(s['id'], 0)
            if vechi:
                self.ack_pub.publish(String(data=f'CLOSE {vechi}'))
            s['track'] = 0
            ultima = self.ultima.get(vechi)

            def vazut():
                # He comes back where he hid, in the middle of the base, not at his breach:
                # the new track next to the last known position of the old one is him.
                if ultima is not None:
                    legate = set(self.legat.values())
                    for i, t in sorted(self.amenintari_vii().items()):
                        # The old id too: a track that comes back before the tracker drops
                        # it keeps its number, and then nobody new appears to look for.
                        if i in legate or t.state != Track.STATE_TRACKED:
                            continue
                        if math.dist((t.position.x, t.position.y), ultima) <= self.g('reluare_m'):
                            self.legat[s['id']] = i
                            self.vazute.add(i)
                            self.get_logger().info(f'{s["id"]} vazut din nou -> track T{i}')
                            return True
                self.leaga_trackuri([s])
                return bool(self.legat.get(s['id']))
            if self.asteapta_conditie(vazut, self.g('reluare_s')):
                return 'reincearca'
            self.get_logger().warn(f'{s["id"]} nu a mai fost vazut in {self.g("reluare_s"):.0f} s')
            self.inchide_incidentul(s)
            return 'renunta'
        self.inchide_incidentul(s)
        return 'renunta'

    def stare_sigura(self, motiv):
        self.get_logger().error(f'MISIUNE OPRITA, stare sigura: {motiv}')
        self.tasking_pub.publish(String(data='CLEAR'))
        pazeste = [r for r in self.robots if (self.roles.get(r) or (None,))[0] == R.GUARD]
        if pazeste:
            self.get_logger().warn(f'stare sigura confirmata: obiectivul este pazit de {pazeste[0]}')
        else:
            self.get_logger().error('stare sigura NECONFIRMATA: obiectivul nu este pazit')

    # -- the measurement ------------------------------------------------------
    def evalueaza(self):
        """The criteria of P1, on the true positions of the emulator (evaluation only)."""
        sarcini = self.scenariu_curent['sarcini']
        sfarsit = self.timp_misiune()
        contacte, marje, opriti, la_obiectiv = [], [], 0, 0
        for spec in sarcini:
            a = self.adevar.get(spec['id'], {})
            alarma = float(spec.get('alarma_s', 0.0))
            t_contact = a.get('t_contact_s', -1.0)
            if a.get('t_la_obiectiv_s', -1.0) >= 0.0 or a.get('stare') == 'at_objective':
                la_obiectiv += 1
            if t_contact is not None and t_contact >= 0.0:
                opriti += 1
                contacte.append(max(0.0, t_contact - alarma))
                marje.append(float(a.get('marja_s', 0.0)))
            else:
                # Never stopped: penalised, as a post that was never served at P2.
                contacte.append(max(0.0, sfarsit - alarma) + 60.0)
                marje.append(-60.0)
        return dict(intrusi=len(sarcini), opriti=opriti, la_obiectiv=la_obiectiv,
                    contact_mediu_s=round(sum(contacte) / len(contacte), 1) if contacte else 0.0,
                    contact_max_s=round(max(contacte), 1) if contacte else 0.0,
                    marja_min_s=round(min(marje), 1) if marje else 0.0,
                    distanta_m=round(sum(self.drum.values()), 1),
                    decizii_fara_estimare=self.fara_estimare)


if __name__ == '__main__':
    ruleaza(MisiuneFOB3)
