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

Pure logic, no ROS: alarm_node feeds it the messages, tests feed it plain values.
"""

from __future__ import annotations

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
    active: bool = False

    def hostile(self, track: int, position: XY) -> List[AlarmEvent]:
        """A track is confirmed hostile (repeated calls only update the position)."""
        if track in self.captured:
            return []
        self.loose[track] = position
        out = []
        if track not in self.announced:
            self.announced.add(track)
            out.append(AlarmEvent('HOSTILE', track, position, f'INTRUS IDENTIFICAT - T{track}'))
        return out + self._update()

    def in_custody(self, track: int, position: Optional[XY] = None) -> List[AlarmEvent]:
        """The person of the track was captured (neutralized or escorted)."""
        if track in self.captured or track not in self.announced:
            return []
        self.captured.add(track)
        pos = self.loose.pop(track, position)
        return [AlarmEvent('CAPTURED', track, position or pos, f'INTRUS CAPTURAT - T{track}')] + self._update()

    def gone(self, track: int) -> List[AlarmEvent]:
        """The track no longer exists (closed by the operator or dropped by the tracker)."""
        if self.loose.pop(track, None) is None:
            return []
        return self._update()

    def _update(self) -> List[AlarmEvent]:
        active = bool(self.loose)
        if active == self.active:
            return []
        self.active = active
        return [] if active else [AlarmEvent('CLEAR', text='ALARMA INCHEIATA')]
