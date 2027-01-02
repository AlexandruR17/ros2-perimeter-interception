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
from std_msgs.msg import Bool, String, UInt32

from perimeter_defense.core.contain import heading_point
from perimeter_defense.core.geodesic import GeodesicGrid
from perimeter_defense_msgs.msg import (Custody, RoleAssignment, Track, TrackArray,
                                        Transponder)
from perimeter_defense_sim.start_position import (TOPIC_REPORT, TOPIC_REQUEST, missing,
                                                  read_report)
from perimeter_defense_world.geometry import load_layout
from saii4 import Misiune, Rezultat, StareNecunoscuta, ruleaza

import decizie
import final
import jurnal
import tablou
from urmarire import urmas
from decizie import Amenintare, Ugv
from pas import Pas, callsign
from pas_predare import PasPredare

R = RoleAssignment
THREAT = (Track.STATE_ALERT, Track.STATE_TRACKED, Track.STATE_LOST)
CLASE = {Track.CLASS_HOSTILE: 'ostil', Track.CLASS_FRIEND: 'propriu',
         Track.CLASS_UNKNOWN: 'neidentificat'}
BUSY = (R.HOLD, R.ESCORT, R.SAFE)


class MisiuneFOB3(Misiune):
    NUME = 'aparare_perimetru'
    COLOANE_PROPRII = ['intrusi', 'opriti', 'la_obiectiv', 'contact_mediu_s', 'contact_max_s',
                       'marja_min_s', 'distanta_m', 'decizii_fara_estimare',
                       'stare_finala', 'izolati', 'brese_preluate', 't_securizat_s',
                       'motiv_stare']
    REINCERCARI_MAX = 1

    def configureaza(self):
        p = self.declare_parameter
        p('robots', ['lup2', 'lup3'])
        p('viteza_presupusa', 0.4)        # m/s, floor under the speed the tracker measures: a
                                          #   track that is standing still would otherwise have an
                                          #   endless margin. Low enough that the difference
                                          #   between a slow and a hurried intruder, which is what
                                          #   decides who is taken first, is not flattened away.
        p('viteza_planificare', 1.35)     # m/s, assumed UGV speed (the allocator uses the same)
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
        p('redenumire_m', 1.0)            # m, the track of a task is gone and this close to it there is
                                          #   a hostile one: the same person under another number
        p('reluare_m', 10.0)              # m, a new track this close to where the lost one
                                          #   vanished is the same intruder, seen again
        p('pregatire_s', 180.0)           # s to bring both UGVs back to patrol
        p('stare_finala_s', 90.0)         # s to wait, after the last incident, for the base to
                                          #   be secured again: the last person locked in the
                                          #   detention building and the last breach held by a
                                          #   soldier. Only waited for when every incident was
                                          #   confirmed; a mission already lost is not held up.
                                          #   Generous on purpose: waiting a minute too long
                                          #   on a mission that went wrong costs a minute,
                                          #   while waiting too little turns a mission that
                                          #   went right into a PARTIALA.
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
        self.sarcina_acum = None          # the task whose steps are running
        self.vazute = set()               # tracks already bound or seen
        self.prima = {}                   # track -> position where it was first seen
        self.ultima = {}                  # track -> position where it was seen last. The first
                                          #   tracks can arrive before the first mission is
                                          #   prepared, so both start here as well.
        self.propunere = None             # the last proposal of a rule
        self.jur = jurnal.Jurnal()        # the states of the current mission, in order
        self.custodie = {}                # track -> latest custody state reported by radio
        self.brese_preluate = []          # breaches a human has taken over, by their name
        self.ordinea = []                 # the incidents in the order the rule chose them
        self.curent = ''                  # the incident being served right now
        self.final_tablou = None          # the end state, once the mission has settled
        self.prima_t = {}                 # track -> mission time when it was first seen
        self.paza_misiune = True          # the objective stayed guarded through every step
        self.necunoscut = False           # a step reported an unknown state: the result is not
                                          #   the mission's to settle, so it is left alone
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
        self.create_subscription(Custody, '/perimeter/custody', self.on_custodie, 20)
        self.create_subscription(String, '/perimeter/breaches_held', self.on_preluate, latched)
        self.create_subscription(String, '/perimeter/sealed', self.on_sealed, latched)
        # The mission picture for the command centre: what the dashboard cannot read
        # from the defense topics alone - whose turn it is, why, and how it ended.
        self.tablou_pub = self.create_publisher(String, '/mission/state', latched)
        self.create_timer(0.5, self.publica_tabloul)
        self.ack_pub = self.create_publisher(String, '/c2/ack', 10)
        self.tasking_pub = self.create_publisher(String, '/c2/tasking', 10)
        self.start_pub = self.create_publisher(Bool, TOPIC_REQUEST, 10)
        self.la_start = {}                # who reports his start position -> (there, t)
        self.create_subscription(String, TOPIC_REPORT, self.on_la_start, 10)
        self.neutralize_pub = self.create_publisher(UInt32, '/threats/neutralize', 10)

    def g(self, nume):
        return self.get_parameter(nume).value

    # -- inputs -------------------------------------------------------------
    def on_tracks(self, m):
        inainte = self.tracks
        self.tracks = {int(t.id): t for t in m.tracks}
        self.urmeaza_redenumirea(inainte)
        self.t_tracks = self.secunde()
        for i, t in self.tracks.items():
            # Where each track was first seen. A task is bound to its breach by this and
            # not by where the track stands now: the second incident is often looked at
            # only after the first one is over, and by then its intruder is far from the
            # fence he came through.
            self.prima.setdefault(i, (t.position.x, t.position.y))
            self.prima_t.setdefault(i, self.timp_misiune())
            self.ultima[i] = (t.position.x, t.position.y)   # and where it was seen last

    def urmeaza_redenumirea(self, inainte):
        """A bound track that the tracker merged into the alert of the same person: the
        task keeps the person, not the number (noduri/urmarire.py)."""
        for sid, i in list(self.legat.items()):
            if not i or i not in inainte or i in self.tracks:
                continue
            ostili = {k: (t.position.x, t.position.y) for k, t in self.tracks.items()
                      if t.state == Track.STATE_TRACKED and t.classification == Track.CLASS_HOSTILE}
            nou = urmas(self.ultima.get(i), ostili, self.legat.values(), self.g('redenumire_m'))
            if nou is None:
                continue
            self.legat[sid] = nou
            self.vazute.add(nou)
            if self.sarcina_acum is not None and self.sarcina_acum['id'] == sid:
                self.sarcina_acum['track'] = nou
            self.get_logger().info(f'{sid}: track T{i} a devenit T{nou} (aceeasi persoana)')

    def on_role(self, m):
        self.roles[m.robot] = (m.role, int(m.track_id), self.secunde())

    def on_la_start(self, m):
        r = read_report(m.data)
        if r is not None:
            self.la_start[r[0]] = (r[1], self.secunde())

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

    def on_custodie(self, m):
        """Who has which person: the escort reports it by radio.

        The hand-over is not the end of an incident. The person is taken over by a
        soldier (ON_SCENE), walked to the detention building (ESCORTING) and locked
        in it (DETAINED), and only the last of those three leaves the base as it was
        before he climbed the fence.
        """
        track, stare = int(m.track_id), int(m.state)
        vechi = self.custodie.get(track)
        self.custodie[track] = stare
        if stare == vechi:
            return
        cine = self.intrusul(track)
        if not cine:
            return
        if stare == Custody.ESCORTING:
            self.jur.adauga(self.timp_misiune(), 'predare', jurnal.ESCORTA, cine, m.escort)
        elif stare == Custody.DETAINED:
            self.jur.adauga(self.timp_misiune(), 'predare', jurnal.IZOLARE, cine, m.escort)

    def on_preluate(self, m):
        """Breaches a GIR soldier has held long enough to count as taken over."""
        self.adauga_brese(m, jurnal.BRESA_PRELUATA)

    def on_sealed(self, m):
        """Breaches the reinforcement team closed, when it is out there at all.

        Closing the way in is more than taking a breach over, so it counts as
        taken over too: a breach nobody can walk through is in human hands.
        """
        self.adauga_brese(m, jurnal.BRESA_FIXATA)

    def adauga_brese(self, m, eveniment):
        """Breaches reported in human hands, by either route.

        The take-over is marked the first time a breach comes into human hands,
        whoever reported it, so the mark of an intervention run means the same
        thing as the mark of a nominal one. The team closing the way in is a
        second, rarer mark on top of it.
        """
        try:
            brese = sorted(set(json.loads(m.data)))
        except ValueError:
            return
        t = self.timp_misiune()
        for n in brese:
            if n not in self.brese_preluate:
                self.brese_preluate.append(n)
                self.jur.adauga(t, 'misiune', jurnal.BRESA_PRELUATA, n)
            if eveniment == jurnal.BRESA_FIXATA and self.jur.prima(eveniment, n) is None:
                self.jur.adauga(t, 'misiune', jurnal.BRESA_FIXATA, n)

    def intrusul(self, track):
        """Which task's intruder a track belongs to, or '' when it is nobody's."""
        return next((k for k, v in self.legat.items() if v == track), '')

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
            # The journal can only name the person once the track is his: until then
            # there is a track and a scenario, and nothing that joins them.
            self.jur.adauga(float(s.get('alarma_s', 0.0)), 'emulator', jurnal.ALARMA,
                            s['id'], f'bresa {s.get("bresa", "north")}')
            self.jur.adauga(self.prima_t.get(i, self.timp_misiune()), 'misiune',
                            jurnal.DETECTIE, s['id'], f'T{i}')
            self.jur.adauga(self.timp_misiune(), 'misiune', jurnal.CLASIFICARE, s['id'],
                            CLASE.get(t.classification, 'necunoscut'))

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
        t = self.timp_misiune()
        self.jur.adauga(t, 'misiune', jurnal.DECIZIE, s['id'], prop.motiv)
        self.jur.adauga(t, 'misiune', jurnal.ALOCARE, s['id'], prop.ugv)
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
        self.prima, self.ultima, self.prima_t = {}, {}, {}
        self.jur.goleste()
        self.custodie, self.brese_preluate = {}, []
        self.ordinea, self.curent, self.final_tablou = [], '', None
        self.paza_misiune, self.necunoscut = True, False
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
        self.la_start = {}
        cerut = [-1e9]

        def nesositi():
            # Every mission starts from the same places, whatever the previous one was and
            # whoever decided in it. Asked again every second: silence lets them go.
            if self.secunde() - cerut[0] >= 1.0:
                cerut[0] = self.secunde()
                self.start_pub.publish(Bool(data=True))
            return missing(self.robots, self.la_start, self.secunde())

        def gata():
            lipsesc = nesositi()
            for r in self.robots:                 # a lost track keeps a UGV on SEARCH or GUARD
                v = self.roles.get(r)
                if v and v[0] in (R.SEARCH, R.GUARD) and v[1] and \
                        self.secunde() - inchise.get(v[1], -1e9) > 1.0:
                    inchise[v[1]] = self.secunde()
                    self.ack_pub.publish(String(data=f'CLOSE {v[1]}'))
            roluri = [self.roles.get(r) for r in self.robots]
            return (not lipsesc and self.grid is not None and self.proaspat(self.t_tracks, 2.0)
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
                     else f'nu sunt in patrulare: {lipsa}' if lipsa
                     else f'nu sunt la punctul de start: {nesositi()}')
            self.start_pub.publish(Bool(data=False))
            return Rezultat('ESUAT', f'starea de inceput nu a fost atinsa: {de_ce}')
        self.repune_emulatoarele()        # a new mission starts without an active failure
        self.asteapta(1.0)
        self.start_pub.publish(Bool(data=False))
        return True

    def pas_cu_jurnal(self, pas, s):
        """Run a step and return (when it started, its row).

        A step measures its own marks from its own start. They are put back on the
        mission's clock here, which is the only place that knows when that was.
        """
        t0 = self.timp_misiune()
        try:
            rand = self.ruleaza_pas(pas, s)
        except StareNecunoscuta:
            # The state of the system is unknown: what the mission ended as is not
            # the mission's to settle, so the end state leaves the result alone.
            self.necunoscut = True
            raise
        if rand.get('paza_ok') is False:
            self.paza_misiune = False
        return t0, rand

    def marca(self, t0, rand, cheie, eveniment, s, sursa, detaliu=''):
        """One mark a step reported, written into the journal on the mission's clock."""
        try:
            t = t0 + float(rand.get(cheie))
        except (TypeError, ValueError):
            return                        # the step never got that far
        self.jur.adauga(t, sursa, eveniment, s['id'], detaliu)

    def executa_sarcina(self, s):
        """One incident: intercept, then hand over to the personnel."""
        self.curent = str(s.get('id', ''))
        if self.curent not in self.ordinea:
            self.ordinea.append(self.curent)
        if not self.legat.get(s['id']):
            self.leaga_trackuri([s])
        self.sarcina_acum = s
        s['track'] = self.legat.get(s['id'], 0)
        s.setdefault('robot', '')
        if not s['track']:
            return False, f'{s["id"]} nu are un track urmarit'
        t0, rand = self.pas_cu_jurnal(self.interceptare, s)
        if rand['confirmat'] != 'da':
            return False, rand['motiv']
        # The block is verified at the end of the step, on fresh positions, and the
        # confirmation covers the stop as well: he is in front of him, in the cone,
        # standing still. So the mark of the block is where the step ends.
        self.jur.adauga(t0 + float(rand.get('durata_s') or 0.0), 'interceptare',
                        jurnal.BLOCARE, s['id'],
                        f'{s.get("robot", "")}, marja {rand.get("marja_s", "")} s')
        t0, rand = self.pas_cu_jurnal(self.predare, s)
        self.marca(t0, rand, 'cerere_s', jurnal.CERERE, s, 'predare')
        self.marca(t0, rand, 'sosire_s', jurnal.SOSIRE, s, 'predare',
                   str(rand.get('soldat', '')))
        self.marca(t0, rand, 'predare_s', jurnal.PREDARE, s, 'predare')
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
        self.jur.adauga(self.timp_misiune(), 'misiune', jurnal.ESEC, s['id'], motiv or '')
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
            self.jur.adauga(self.timp_misiune(), 'misiune', jurnal.PIERDERE, s['id'],
                            'searching for him')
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
                            self.jur.adauga(self.timp_misiune(), 'misiune', jurnal.RELUARE,
                                            s['id'], f'T{i}')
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
        self.jur.adauga(self.timp_misiune(), 'misiune', jurnal.STARE_SIGURA, 'misiune',
                        motiv or '')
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
        rand = dict(intrusi=len(sarcini), opriti=opriti, la_obiectiv=la_obiectiv,
                    contact_mediu_s=round(sum(contacte) / len(contacte), 1) if contacte else 0.0,
                    contact_max_s=round(max(contacte), 1) if contacte else 0.0,
                    marja_min_s=round(min(marje), 1) if marje else 0.0,
                    distanta_m=round(sum(self.drum.values()), 1),
                    decizii_fara_estimare=self.fara_estimare)
        rand.update(self.incheie())
        return rand

    # -- the end state of the mission -----------------------------------------
    def ostili_liberi(self):
        """Hostile tracks still loose inside the perimeter: not locked up, not gone."""
        return sorted(f'T{i}' for i in self.amenintari_vii()
                      if self.custodie.get(i) != Custody.DETAINED)

    def la_patrulare(self):
        return [r for r in self.robots if (self.roles.get(r) or (None,))[0] == R.PATROL]

    def cale_langa_misiuni(self, sufix):
        """A file next to the mission results, following the same redirect they do."""
        baza = str(self.get_parameter('csv_misiuni').value)
        radacina = baza[:-4] if baza.lower().endswith('.csv') else baza
        return f'{radacina}_{sufix}.csv'

    def incheie(self):
        """Wait for the base to be secured again, write the journal, say what is true.

        Called at the end of the mission, after its duration has already been
        measured, so the wait does not inflate the duration. What it waits for is
        the tail of the mission: the escort walking the last person to the detention
        building and the soldier holding the last breach both set off while the
        mission was still running, so the tail is normally short.

        The wait only happens when every incident was confirmed. A mission that is
        already lost is not held up for a minute to find out how it was lost, and
        one whose steps reported an unknown state is not touched at all.
        """
        sarcini = self.scenariu_curent['sarcini']
        gata = not getattr(self, 'ramase_la_final', []) and not self.necunoscut
        opriti = [s['id'] for s in sarcini
                  if float((self.adevar.get(s['id']) or {}).get('t_contact_s', -1.0)) >= 0.0]
        brese = [s.get('bresa', 'north') for s in sarcini if self.legat.get(s['id'])]

        def izolati():
            return [s['id'] for s in sarcini
                    if self.custodie.get(self.legat.get(s['id'], 0)) == Custody.DETAINED]

        def acum():
            return final.stare_finala(ostili_liberi=self.ostili_liberi(), opriti=opriti,
                                      izolati=izolati(), brese_folosite=brese,
                                      brese_preluate=self.brese_preluate,
                                      paza_ok=self.paza_misiune, ugvuri=self.robots,
                                      la_patrulare=self.la_patrulare())
        if gata:
            self.asteapta_conditie(lambda: acum()[0] == final.SECURIZAT,
                                   self.g('stare_finala_s'))
        stare, motiv = acum()
        t = round(self.timp_misiune(), 1)
        self.get_logger().info(f'stare finala: {stare}' + (f' ({motiv})' if motiv else '')
                               + f' · izolati {final.numara(opriti, izolati())}'
                               + f' · brese preluate {final.numara(brese, self.brese_preluate)}')
        self.jur.adauga(t, 'misiune', jurnal.SFARSIT, 'misiune',
                        f'{stare}: {motiv}' if motiv else stare)
        self.scrie_jurnalul(sarcini)
        rand = dict(stare_finala=stare, motiv_stare=motiv or 'ok',
                    izolati=final.numara(opriti, izolati()),
                    brese_preluate=final.numara(brese, self.brese_preluate),
                    t_securizat_s=t if stare == final.SECURIZAT else '')
        # The same figures for the command centre, so the panel settles with the row.
        self.curent = ''
        self.final_tablou = dict(stare=stare, motiv=motiv, izolati=rand['izolati'],
                                 brese_preluate=rand['brese_preluate'],
                                 t_securizat_s=rand['t_securizat_s'])
        if gata:
            rez, mv = final.rezultat_final('COMPLETA', stare, 'ok', motiv)
            if rez != 'COMPLETA':
                # The line the framework prints was written before this ran, so it
                # still says COMPLETA: say here what the CSV will say.
                self.get_logger().warn(f'sarcinile au fost confirmate, dar baza nu a fost '
                                       f'securizata: misiunea este {rez} ({mv})')
            rand.update(rezultat=rez, motiv=mv)
        return rand

    def publica_tabloul(self):
        """The mission picture, twice a second, for the command centre.

        Latched, so a browser opened in the middle of a series is given the
        picture at once instead of an empty panel. A mistake here must never
        stop a mission, so it is reported and the mission carries on.
        """
        try:
            sc = getattr(self, 'scenariu_curent', None) or {}
            t = tablou.tablou(
                self.jur, serie=getattr(self, 'serie', ''), misiune=self.misiune,
                din=int(self.g('misiuni')), scenariu=self.scenariu,
                nume_scenariu=str(sc.get('nume', '')), decizie=self.decizie,
                t_s=self.timp_misiune(), sarcini=sc.get('sarcini', ()),
                track_de=self.legat, ordine=self.ordinea, curent=self.curent,
                brese_preluate=self.brese_preluate, stare_finala=self.final_tablou)
            self.tablou_pub.publish(String(data=json.dumps(t, ensure_ascii=False)))
        except Exception as e:                  # the mission comes before its panel
            self.get_logger().error(f'tabloul misiunii: {e}')

    def scrie_jurnalul(self, sarcini):
        """The journal of the mission, and one row per intervention, next to the results."""
        randuri = [jurnal.rand_interventie(
            self.jur, self.serie, self.misiune, s['id'],
            track=f'T{self.legat[s["id"]]}' if self.legat.get(s['id']) else '',
            bresa=str(s.get('bresa', 'north')),
            rezultat=jurnal.rezultat_interventie(self.jur, s['id'])) for s in sarcini]
        try:
            jurnal.scrie_jurnal(self.cale_langa_misiuni('jurnal'), self.serie, self.misiune,
                                self.jur.ordonat())
            jurnal.scrie_interventii(self.cale_langa_misiuni('interventii'), randuri)
        except OSError as e:
            self.get_logger().error(f'jurnalul nu a putut fi scris: {e}')


if __name__ == '__main__':
    ruleaza(MisiuneFOB3)
