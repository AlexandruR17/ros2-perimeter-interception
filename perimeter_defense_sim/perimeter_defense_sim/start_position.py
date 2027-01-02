"""Everybody back to where he stood when the simulation was launched.

Two series of missions can only be compared if their missions start alike. A
UGV used to start each one from wherever the previous one had left it, and
where that is depends on the decision being measured: one rule kept ending
next to the north breach, which is where the first intruder of the next mission
comes in, and the other one on the far side of the base.

Before a mission, whoever runs the exercise publishes True on
/exercise/return_to_start, again every second while it waits. The UGVs go to
the first waypoint of their patrol route, the soldiers to their posts, and each
of them reports on /exercise/at_start. False, or silence, lets them go: an
exercise that dies leaves nobody standing.

Pure module, no ROS.
"""
from __future__ import annotations

import json
from typing import Dict, Iterable, Optional, Tuple

TOPIC_REQUEST = '/exercise/return_to_start'
TOPIC_REPORT = '/exercise/at_start'


class StartRequest:
    """Whether the return to the start is being asked for now."""

    def __init__(self, timeout_s: float = 5.0) -> None:
        self.timeout_s = timeout_s
        self.asked_at: Optional[float] = None

    def update(self, wanted: bool, now: float) -> bool:
        """Take a message in. Returns True when it starts a new request."""
        new = wanted and not self.active(now)
        self.asked_at = now if wanted else None
        return new

    def active(self, now: float) -> bool:
        return self.asked_at is not None and now - self.asked_at <= self.timeout_s


def report(name: str, there: bool) -> str:
    return json.dumps({'name': name, 'there': bool(there)})


def read_report(text: str) -> Optional[Tuple[str, bool]]:
    try:
        d = json.loads(text)
        return str(d['name']), bool(d['there'])
    except (ValueError, KeyError, TypeError):
        return None


def missing(required: Iterable[str], reports: Dict[str, Tuple[bool, float]], now: float,
            fresh_s: float = 3.0) -> list:
    """Who is not at his start yet: the required ones that are not there or say
    nothing, and whoever else reports that he is still on his way."""
    fresh = {n: there for n, (there, t) in reports.items() if now - t <= fresh_s}
    return sorted({n for n in required if not fresh.get(n, False)}
                  | {n for n, there in fresh.items() if not there})
