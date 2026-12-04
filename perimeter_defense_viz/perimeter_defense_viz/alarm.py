"""Base alarm: when it sounds and which events the operator is told about.

The alarm sounds while at least one intruder confirmed as hostile is loose:
not yet taken over by a soldier (or a UGV in the capture mode) and not closed
by the operator. Two events are announced once per track, as temporary
banners in the dashboard and in RViz:

  HOSTILE   the IFF confirmed the track as hostile (HOSTILE_CONFIRMED alert,
            or a hostile track seen first on /threats/tracks);
  CAPTURED  the person is in custody: the track became NEUTRALIZED, or the
            escort reported ESCORTING / DETAINED;
  CLEAR     no hostile left loose: the alarm stops.

A lost track keeps the alarm on for `linger` seconds: the tracker often gives
the same person a new id after losing him for a moment (behind a building,
next to a soldier). A new hostile track within `same_distance` of a recently
lost one is taken as the same person: no second banner.

Pure logic, no ROS: alarm_node feeds it the messages, tests feed it plain values.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

XY = Tuple[float, float]


@dataclass
class AlarmEvent:
    kind: str                  # HOSTILE, CAPTURED or CLEAR
    track: int = 0
    position: Optional[XY] = None
    text: str = ''


@dataclass
class AlarmModel:
    loose: Dict[int, XY] = field(default_factory=dict)      # hostile, not in custody
    captured: Set[int] = field(default_factory=set)
    announced: Set[int] = field(default_factory=set)
    lost: Dict[int, Tuple[XY, float]] = field(default_factory=dict)   # recently lost: position, time
    active: bool = False
    linger: float = 30.0            # s the alarm stays on after a hostile track is lost
    same_distance: float = 6.0      # m, a new hostile track this close to a lost one: same person
    now: float = 0.0

    def hostile(self, track: int, position: XY, now: Optional[float] = None) -> List[AlarmEvent]:
        """A track is confirmed hostile (repeated calls only update the position)."""
        self._clock(now)
        if track in self.captured:
            return []
        self.loose[track] = position
        out = []
        if track not in self.announced:
            self.announced.add(track)
            same = [t for t, (p, _) in self.lost.items() if math.dist(p, position) <= self.same_distance]
            if same:
                self.lost.pop(same[0])          # reacquired: no second banner
            else:
                out.append(AlarmEvent('HOSTILE', track, position, f'INTRUS IDENTIFICAT - T{track}'))
        return out + self._update()

    def in_custody(self, track: int, position: Optional[XY] = None,
                   now: Optional[float] = None) -> List[AlarmEvent]:
        """The person of the track was captured (neutralized or escorted)."""
        self._clock(now)
        if track in self.captured or track not in self.announced:
            return []
        self.captured.add(track)
        pos = self.loose.pop(track, position)
        return [AlarmEvent('CAPTURED', track, position or pos, f'INTRUS CAPTURAT - T{track}')] + self._update()

    def gone(self, track: int, now: Optional[float] = None) -> List[AlarmEvent]:
        """The track no longer exists (closed by the operator or dropped by the tracker)."""
        self._clock(now)
        pos = self.loose.pop(track, None)
        if pos is None:
            return []
        self.lost[track] = (pos, self.now)
        return self._update()

    def tick(self, now: float) -> List[AlarmEvent]:
        """Called periodically: lost tracks older than linger stop the alarm."""
        self._clock(now)
        return self._update()

    def _clock(self, now: Optional[float]) -> None:
        if now is not None:
            self.now = now
        self.lost = {t: v for t, v in self.lost.items() if self.now - v[1] <= self.linger}

    def _update(self) -> List[AlarmEvent]:
        active = bool(self.loose) or bool(self.lost)
        if active == self.active:
            return []
        self.active = active
        return [] if active else [AlarmEvent('CLEAR', text='ALARMA INCHEIATA')]
