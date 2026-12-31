"""Identification friend or foe from transponders.

Own personnel carry transponders that report a noisy position once per
second. Each round, the recent transponder fixes are associated one-to-one
with the lidar tracks (Hungarian algorithm on the distance, with a gate);
the fix age is compensated with the track velocity.

Classification of a track:
  FRIEND   a transponder matched it min_matches times in a row (the fixes of a
           soldier who walks past an intruder, or who leads a detainee across
           his way, are not enough: that lasts two or three seconds)
           and within the last friend_hold seconds, or
           it was FRIEND when the lidar lost it (no new evidence while LOST)
  HOSTILE  tracked by lidar continuously for hostile_after seconds without a
           transponder (a short clutter track that goes LOST never qualifies)
           (any match, even a single one, restarts that time after friend_hold:
           an own soldier must never be declared hostile)
  UNKNOWN  otherwise (fence or spot report only, or too recent to decide)
Captured (neutralized) tracks keep their class and take no part in the
association, so a soldier escorting a detainee is not confused with him.

Own robots broadcast their localization like a transponder. Their body is
already removed by the person detector, so the track closest to a robot fix
is often the intruder the robot is about to capture: robot fixes therefore
use a much smaller gate (robot_gate, robots are well localized) and never
match a track that is already HOSTILE. With hostile_sticky (the default) no
fix at all claims a track that is already HOSTILE: a soldier taking an
intruder over stands next to him for the whole handover, which is many
matches, and the intruder would otherwise be read as one of ours.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from perimeter_defense.core.association import associate

XY = Tuple[float, float]

UNKNOWN = 0
FRIEND = 1
HOSTILE = 2

ALERT = 0
TRACKED = 1
LOST = 2
NEUTRALIZED = 3


@dataclass
class IffParams:
    gate: float = 2.0            # m, max distance between a fix and a track
    min_matches: int = 4         # consecutive matches before a track is FRIEND
    max_fix_age: float = 1.5     # s, older fixes are ignored
    friend_hold: float = 3.0     # s a track stays FRIEND after its last match
    hostile_after: float = 2.0   # s of lidar tracking without transponder -> HOSTILE
    robot_gate: float = 0.6      # m, max distance between a robot fix and a track
    hostile_sticky: bool = True  # a fix never claims a track that is already HOSTILE
    claim_drift: float = 1.2     # m a track may walk away from the fix that is claiming it


@dataclass
class TrackView:
    """What the IFF needs from a track."""

    id: int
    state: int
    position: XY
    velocity: XY
    classification: int = UNKNOWN    # as published by the tracker


@dataclass
class Fix:
    transponder: str
    position: XY
    stamp: float
    robot: bool = False          # own UGV (localization) rather than a soldier's transponder


@dataclass
class TrackIff:
    classification: int = UNKNOWN
    transponder: str = ''
    last_match: float = -math.inf
    matches: int = 0
    lidar_since: Optional[float] = None     # start of the current lidar tracking
    last_state: int = ALERT
    claim_by: str = ''                      # the transponder claiming the track right now
    claim_track: Optional[XY] = None        # where the track was when it began claiming it
    claim_fix: Optional[XY] = None          # and where the transponder was
    claim_stamp: float = -math.inf          # stamp of the last fix counted as a match
    claim_seen: float = -math.inf           # last time the two were within the gate
    claim_denied: bool = False              # the track walked away from this transponder


@dataclass
class IffClassifier:
    params: IffParams = field(default_factory=IffParams)
    tracks: Dict[int, TrackIff] = field(default_factory=dict)

    def update(self, tracks: Sequence[TrackView], fixes: Sequence[Fix], now: float) -> Dict[int, TrackIff]:
        """Associate the fixes with the tracks and update every track's class."""
        p = self.params
        live = {t.id for t in tracks}
        self.tracks = {k: v for k, v in self.tracks.items() if k in live}
        for t in tracks:
            if t.id not in self.tracks and t.classification == HOSTILE:
                # An alert track that took over a hostile lidar track keeps its class.
                self.tracks[t.id] = TrackIff(HOSTILE, lidar_since=now - p.hostile_after,
                                             last_state=TRACKED)
            info = self.tracks.setdefault(t.id, TrackIff())
            if t.classification == HOSTILE and info.classification == UNKNOWN:
                # The tracker merged a hostile lidar track into this alert track.
                info.classification, info.lidar_since = HOSTILE, now - p.hostile_after
            if t.state == TRACKED and (info.lidar_since is None or info.last_state != TRACKED):
                info.lidar_since = now      # first seen, or re-acquired after LOST
            elif t.state != TRACKED:
                info.lidar_since = None     # the time without transponder must be continuous
            info.last_state = t.state

        # Only lidar tracks can be matched: fence and spot alerts are too coarse,
        # captured persons keep their class.
        candidates = [t for t in tracks if t.state in (TRACKED, LOST)]
        fresh = latest_fixes([f for f in fixes if now - f.stamp <= p.max_fix_age])
        if candidates and fresh:
            cost = np.array([[self._cost(t, f, now) for f in fresh] for t in candidates])
            matches, _, _ = associate(cost, p.gate)
            for i, j in matches:
                t, f = candidates[i], fresh[j]
                info = self.tracks[t.id]
                if f.transponder != info.claim_by or now - info.claim_seen > p.friend_hold:
                    info.claim_by, info.claim_denied = f.transponder, False
                    info.claim_track, info.claim_fix = t.position, f.position
                    info.matches, info.claim_stamp = 0, -math.inf
                info.claim_seen = now
                if info.claim_denied:
                    continue
                # A transponder is carried: our man and his fix walk away together. A
                # track that walks off while the fix stays where it is belongs to somebody
                # going past - the soldier holding a breach stands a metre from everyone
                # who comes through it, and his transponder used to make the intruder one
                # of ours for as long as the walk past lasted. Once that is clear, nothing
                # of the claim counts: neither the matches it had gathered towards FRIEND,
                # nor the time it bought the track against being called hostile.
                if (math.dist(t.position, info.claim_track)
                        - math.dist(f.position, info.claim_fix)) > p.claim_drift:
                    info.claim_denied = True
                    info.matches, info.last_match, info.transponder = 0, -math.inf, ''
                    continue
                info.last_match, info.transponder = now, f.transponder
                if f.stamp > info.claim_stamp:    # one fix is one match, however often it is read
                    info.claim_stamp = f.stamp
                    info.matches += 1

        for t in tracks:
            info = self.tracks[t.id]
            if t.state == NEUTRALIZED:
                continue
            if now - info.last_match <= p.friend_hold and (
                    info.matches >= p.min_matches or info.classification == FRIEND):
                info.classification = FRIEND
            elif t.state == LOST and info.classification == FRIEND:
                pass
            elif (info.lidar_since is not None
                  and now - max(info.lidar_since, info.last_match + p.friend_hold) >= p.hostile_after):
                info.classification, info.transponder = HOSTILE, ''
            elif info.classification == FRIEND:
                info.classification, info.transponder = UNKNOWN, ''
        return self.tracks

    def _cost(self, t: TrackView, f: Fix, now: float) -> float:
        d = _fix_distance(t, f, now)
        hostile = self.tracks[t.id].classification == HOSTILE
        if f.robot and (d > self.params.robot_gate or hostile):
            return math.inf
        if hostile and self.params.hostile_sticky:
            # A soldier sent to take a hostile person over stands at his position for as
            # long as the handover lasts, and that is many fixes, not the one fix of
            # somebody walking past. Without this his transponder claims the track, the
            # intruder reads as one of ours, every robot is released and the objective is
            # left unguarded in the middle of an interception. One of our own matches the
            # track long before it is confirmed hostile, so the only way here is from a
            # transponder that was silent; the operator resolves that case.
            return math.inf
        return d


def latest_fixes(fixes: Sequence[Fix]) -> List[Fix]:
    """Most recent fix of each transponder."""
    best: Dict[str, Fix] = {}
    for f in fixes:
        if f.transponder not in best or f.stamp > best[f.transponder].stamp:
            best[f.transponder] = f
    return list(best.values())


def _fix_distance(t: TrackView, f: Fix, now: float) -> float:
    age = max(0.0, now - f.stamp)
    x = t.position[0] - t.velocity[0] * age
    y = t.position[1] - t.velocity[1] * age
    return math.hypot(x - f.position[0], y - f.position[1])
