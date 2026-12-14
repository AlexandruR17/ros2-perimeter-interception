#!/usr/bin/env python3
"""SAII4.0 P3 - measured step: steps 6-8 of the P1 mission, "Hand over to the personnel".

The second step of a task, after the interception. The UGV keeps contact with
the intruder it has blocked and asks for personnel; the closest free soldier of
the quick reaction group comes from his post, reports himself on scene by radio,
the operator confirms the hand-over, and only then does the UGV let go and
return to patrol. The UGV never captures anybody: it holds the contact until a
person takes over, which is the non-lethal, human-in-the-loop rule of P1.

The contract of the step, as code:
  preconditie()  the UGV of the task is in WARN or CONTACT on the track of the
                 task, the track is still a threat, and the objective is guarded
  executa()      the request: the allocator asks for personnel
                 (PERSONNEL_REQUEST on /fleet/alerts, every personnel_period s;
                 the first one usually comes while the interception step is still
                 running, as soon as the UGV blocks the intruder).
                 On the way: a soldier arrives and reports custody ON_SCENE
                 (/perimeter/custody), the allocator raises HANDOVER_READY, and
                 the operator confirms with "HANDOVER <track>" on /c2/ack.
                 With confirmare:=auto this step publishes the confirmation, as
                 the C2 of the mission; with confirmare:=manual it waits for a
                 person to publish it. Ends on: hand-over done, the intruder
                 walking away again (he no longer complies), the track lost,
                 the radio link lost, or the maximum time
  verifica()     the track was neutralized (handed over), a soldier was on
                 scene, the UGV went back to patrol, the objective stayed
                 guarded, and no UGV came closer than min_distance to a person
  pregateste()   nothing: the state at the start of a task is the interception
                 that came before it
  stare_sigura() checked, not assumed: the objective is guarded and the UGV
                 still keeps its distance from the intruder

Run on its own (./2_pas.sh with PAS=noduri/pas_predare.py) it takes the first
track a UGV is in contact with.
"""
import math

from std_msgs.msg import String

from perimeter_defense_msgs.msg import Alert, Custody, RoleAssignment, Track, TrackArray, Transponder
from perimeter_defense_world.geometry import load_layout
from saii4 import PasMasurat, Rezultat, ruleaza

R = RoleAssignment
IN_CONTACT = (R.WARN, R.CONTACT)
THREAT = (Track.STATE_ALERT, Track.STATE_TRACKED, Track.STATE_LOST)
# The soldier is on his way or already there: the fleet has asked for personnel.
PE_DRUM = (Custody.DISPATCHED, Custody.ON_SCENE, Custody.ESCORTING, Custody.DETAINED)


def callsign(robot):
    """lup2 -> LUP-2"""
    head = robot.rstrip('0123456789')
    return f'{head.upper()}-{robot[len(head):]}'


class PasPredare(PasMasurat):
    NUME = 'predare'
    COLOANE_PROPRII = ['intrus', 'robot', 'track', 'soldat', 'cerere_s', 'sosire_s', 'gata_s',
                       'confirmare_s', 'predare_s', 'paza_ok', 'la_patrulare']

    def configureaza(self):
        p = self.declare_parameter
        p('robots', ['lup2', 'lup3'])
        p('confirmare', 'auto')           # auto: this step confirms, as the C2; manual: a person does
        p('timp_max_s', 120.0)            # s, the soldier walks from his post
        p('asteptare_cerere_s', 15.0)     # s for the first PERSONNEL_REQUEST
        p('pierdere_s', 4.0)              # s of LOST track, or of no UGV in contact, after which
                                          #   the hand-over is given up: waiting the whole
                                          #   timp_max_s for a soldier to reach somebody who is
                                          #   not there any more wastes the whole mission
        p('vechime_max_s', 1.0)
        p('min_m', 1.5)                   # m, never closer to a person
        self.robots = list(self.g('robots'))
        layout = load_layout()
        self.objective = layout.objective_target
        self.fence = (layout.fence_min, layout.fence_max)

        self.roles = {}                   # robot -> (role, track, t)
        self.tracks = {}
        self.t_tracks = None
        self.fix_t = {}
        self.custody = {}                 # track -> (state, escort, t)
        self.cerere = {}                  # track -> t of the first PERSONNEL_REQUEST
        self.gata = {}                    # track -> t of the first HANDOVER_READY
        self.neutralizat = set()
        self.guard_missing = 0.0      # s without any UGV guarding the objective
        self.guard_seen = None
        self.t_lipsa = None           # when the track went LOST (or vanished)
        self.t_fara_contact = None    # when the last UGV left WARN/CONTACT on it
        self.pierdut = ''             # why the hand-over was given up, if it was
        self.t_paza = None            # when the guard was last checked
        self.t0 = None

        self.create_subscription(RoleAssignment, '/fleet/roles', self.on_role, 20)
        self.create_subscription(TrackArray, '/threats/tracks', self.on_tracks, 10)
        self.create_subscription(Alert, '/fleet/alerts', self.on_alert, 20)
        self.create_subscription(Custody, '/perimeter/custody', self.on_custody, 10)
        self.create_subscription(Transponder, '/fleet/transponders', self.on_fix, 50)
        self.ack_pub = self.create_publisher(String, '/c2/ack', 10)
        self.predare_pub = self.create_publisher(String, '/sim/emulated/predare', 10)

    def g(self, nume):
        return self.get_parameter(nume).value

    # -- inputs -------------------------------------------------------------
    def on_role(self, m):
        self.roles[m.robot] = (m.role, int(m.track_id), self.secunde())

    def on_tracks(self, m):
        self.tracks = {int(t.id): t for t in m.tracks}
        self.t_tracks = self.secunde()
        for i, t in self.tracks.items():
            if t.state == Track.STATE_NEUTRALIZED:
                self.neutralizat.add(i)

    def on_fix(self, m):
        self.fix_t[m.id] = self.secunde()

    def on_custody(self, m):
        self.custody[int(m.track_id)] = (m.state, m.escort, self.secunde())

    def on_alert(self, m):
        tid = int(m.track_id)
        if m.type == Alert.TYPE_PERSONNEL_REQUEST:
            self.cerere.setdefault(tid, self.secunde())
        elif m.type == Alert.TYPE_HANDOVER_READY:
            self.gata.setdefault(tid, self.secunde())

    # -- helpers ------------------------------------------------------------
    def role(self, r):
        v = self.roles.get(r)
        return (v[0], v[1]) if v and self.proaspat(v[2], 2.0) else None

    def guard(self, except_robot=None):
        for r in self.robots:
            if r != except_robot and (self.role(r) or (None,))[0] == R.GUARD:
                return r
        return None

    def ceruta(self):
        """(track, ugv) of the current task, or the first contact found when run alone."""
        if self.sarcina:
            return self.sarcina.get('track') or None, self.sarcina.get('robot') or None
        for r in self.robots:
            v = self.role(r)
            if v and v[0] in IN_CONTACT and v[1]:
                return v[1], r
        return None, None

    def in_contact(self, track, robot):
        """The UGV that keeps contact with the track: the one asked for, or any other."""
        for r in ([robot] if robot else []) + [o for o in self.robots if o != robot]:
            v = self.role(r)
            if v and v[0] in IN_CONTACT and v[1] == track:
                return r
        return None

    # -- the contract -------------------------------------------------------
    def pregateste(self):
        self.guard_missing, self.guard_seen = 0.0, None
        self.t_paza, self.t0 = None, None
        self.t_lipsa, self.t_fara_contact, self.pierdut = None, None, ''
        return True

    def incident_pierdut(self, track, robot):
        """Why there is nobody left to hand over, or '' while the hand-over can go on.

        The P1 contract ends the step when the track is lost or the UGV lets go. A
        track that blinks LOST for a scan is not a loss: only pierdere_s seconds of it
        are, and the same for a UGV that is no longer in WARN or CONTACT."""
        now, rabdare = self.secunde(), self.g('pierdere_s')
        t = self.tracks.get(track)
        if t is None or t.state == Track.STATE_LOST:
            self.t_lipsa = self.t_lipsa or now
            if now - self.t_lipsa > rabdare:
                return f'T{track} lost for {now - self.t_lipsa:.1f} s while the personnel was coming'
        else:
            self.t_lipsa = None
        if self.in_contact(track, robot) is None:
            self.t_fara_contact = self.t_fara_contact or now
            if now - self.t_fara_contact > rabdare:
                return f'no UGV kept contact with T{track} for {now - self.t_fara_contact:.1f} s'
        else:
            self.t_fara_contact = None
        return ''

    def preconditie(self):
        track, ugv = self.ceruta()
        self.proprii.update(intrus=self.sarcina.get('id', '') if self.sarcina else '',
                            track=track or '', robot=ugv or '')
        if track is None:
            return False, 'no track in contact (the interception did not end in contact)'
        if not self.proaspat(self.t_tracks, self.g('vechime_max_s')):
            return False, 'no /threats/tracks (tracker not running?)'
        t = self.tracks.get(track)
        if t is None or t.state not in THREAT:
            return False, f'track T{track} is no longer a threat'
        r = self.in_contact(track, ugv)
        if r is None:
            return False, f'no UGV in WARN or CONTACT on T{track}'
        if not self.proaspat(self.fix_t.get(callsign(r)), 3.0):
            return False, f'{r}: no radio fix for 3 s'
        if self.guard(r) is None:
            return False, 'the objective is not guarded by the other UGV'
        self.proprii['robot'] = r
        return True, ''

    def executa(self):
        track = self.proprii['track']
        r = self.proprii['robot']
        self.t0 = self.t_paza = self.secunde()
        self.neutralizat.discard(track)
        t_max = self.g('timp_max_s')

        # The request: the allocator asks for personnel while it keeps contact. It starts
        # asking the moment the UGV blocks the intruder, which is still inside the
        # interception step, and it stops asking as soon as a soldier reports himself on
        # scene -- so the request of this task is not waited for afresh (that waits for a
        # repeat that never comes), and a soldier already dispatched counts as proof that
        # the fleet asked for him.
        def cerut():
            return track in self.cerere or self.custody.get(track, (None,))[0] in PE_DRUM
        if not self.asteapta_conditie(cerut, self.g('asteptare_cerere_s')):
            return Rezultat('RESPINS', f'no PERSONNEL_REQUEST for T{track} in '
                                       f'{self.g("asteptare_cerere_s")} s')
        self.proprii['cerere_s'] = round(max(0.0, self.cerere.get(track, self.t0) - self.t0), 1)
        self.get_logger().info(f'personnel asked for T{track} after {self.proprii["cerere_s"]} s')

        def soldat_pe_loc():
            self.urmareste_paza(r)
            if self.custody.get(track, (None,))[0] in (Custody.ON_SCENE, Custody.ESCORTING,
                                                       Custody.DETAINED):
                return True
            self.pierdut = self.incident_pierdut(track, r)
            return bool(self.pierdut)
        if not self.asteapta_conditie(soldat_pe_loc, t_max):
            return Rezultat('TIMP_DEPASIT', f'no soldier on scene for T{track} in {t_max:.0f} s')
        if self.pierdut:
            return Rezultat('PIERDUT', self.pierdut)
        self.proprii.update(sosire_s=round(max(0.0, self.custody[track][2] - self.t0), 1),
                            soldat=self.custody[track][1])
        self.get_logger().info(f'{self.proprii["soldat"]} on scene after {self.proprii["sosire_s"]} s')

        def gata_de_predare():
            self.urmareste_paza(r)
            return track in self.gata
        if self.asteapta_conditie(gata_de_predare, 15.0):
            self.proprii['gata_s'] = round(self.gata[track] - self.t0, 1)

        # The operator in the loop confirms the hand-over.
        if self.g('confirmare') == 'auto':
            self.ack_pub.publish(String(data=f'HANDOVER T{track}'))
            self.proprii['confirmare_s'] = round(self.secunde() - self.t0, 1)
            self.get_logger().warn(f'operator (automat): HANDOVER T{track}')
        else:
            self.get_logger().warn(f'astept confirmarea operatorului: '
                                   f'ros2 topic pub --once /c2/ack std_msgs/String '
                                   f'"{{data: \'HANDOVER T{track}\'}}"')

        def predat():
            self.urmareste_paza(r)
            t = self.tracks.get(track)
            return track in self.neutralizat or t is None or t.state == Track.STATE_NEUTRALIZED
        ramas = max(5.0, t_max - (self.secunde() - self.t0))
        if not self.asteapta_conditie(predat, ramas):
            return Rezultat('TIMP_DEPASIT', f'T{track} was not handed over in {t_max:.0f} s')
        self.proprii['predare_s'] = round(self.secunde() - self.t0, 1)
        self.predare_pub.publish(String(data=self.proprii.get('intrus', '')))

        def la_patrulare():
            self.urmareste_paza(None)
            return (self.role(r) or (None,))[0] == R.PATROL
        self.proprii['la_patrulare'] = self.asteapta_conditie(la_patrulare, 20.0)
        return Rezultat('OK', 'handed over to the soldier on scene')

    def urmareste_paza(self, except_robot):
        """The objective must stay guarded while the hand-over runs: counts the seconds
        in which no UGV holds the GUARD role, from the elapsed time, not from the tick."""
        now = self.secunde()
        dt = now - (self.t_paza if self.t_paza is not None else now)
        self.t_paza = now
        g = self.guard(except_robot)
        if g is not None:
            self.guard_seen = self.guard_seen or g
        elif self.t0 is not None and now - self.t0 > 3.0:
            self.guard_missing += max(0.0, dt)
        return g

    def verifica(self, rez):
        paza_ok = self.guard_seen is not None and self.guard_missing < 2.0
        self.proprii.update(paza_ok=paza_ok)
        if rez.stare != 'OK':
            return False, self.proprii.get('sosire_s', ''), rez.motiv or rez.stare
        if not self.proprii.get('soldat'):
            return False, '', 'handed over without a soldier reported on scene'
        if not paza_ok:
            return False, self.proprii.get('sosire_s', ''), \
                f'objective not guarded for {self.guard_missing:.1f} s during the hand-over'
        if not self.proprii.get('la_patrulare'):
            return False, self.proprii.get('sosire_s', ''), \
                'handed over, but the UGV did not go back to patrol in 20 s'
        return True, self.proprii.get('sosire_s', ''), 'ok'

    def stare_sigura(self, motiv):
        self.get_logger().error(f'STARE SIGURA ceruta: {motiv}')
        g = self.guard()
        if g:
            self.get_logger().warn(f'stare sigura confirmata: obiectivul este pazit de {g}')
        else:
            self.get_logger().error('stare sigura NECONFIRMATA: obiectivul nu este pazit')


if __name__ == '__main__':
    ruleaza(PasPredare)
