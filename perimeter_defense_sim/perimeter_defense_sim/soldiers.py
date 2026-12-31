"""Soldier behaviour helpers (simulation side, common base).

A soldier on foot sees a person when the person is inside the fence, within
observe_range and in line of sight (buildings and props block the view, the
chain-link fence does not). After observe_time seconds of continuous sight he
radios a spot report with a coarse position, then repeats it every
report_period seconds while he still sees the person.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from perimeter_defense_world.geometry import BaseLayout

XY = Tuple[float, float]


@dataclass
class ObserverParams:
    observe_range: float = 12.0   # m
    observe_time: float = 1.0     # s of continuous sight before reporting
    report_period: float = 4.0    # s between repeated reports of the same person


@dataclass
class SightingLog:
    """Decides when a soldier radios a spot report about a person."""

    params: ObserverParams = field(default_factory=ObserverParams)
    seen_since: Dict[str, float] = field(default_factory=dict)
    last_report: Dict[str, float] = field(default_factory=dict)

    def update(self, visible: Dict[str, bool], now: float) -> List[str]:
        """visible: person -> in sight now. Returns the persons to report now."""
        out = []
        for person, seen in visible.items():
            if not seen:
                self.seen_since.pop(person, None)
                continue
            since = self.seen_since.setdefault(person, now)
            if (now - since >= self.params.observe_time
                    and now - self.last_report.get(person, -math.inf) >= self.params.report_period):
                self.last_report[person] = now
                out.append(person)
        return out


def can_see(layout: BaseLayout, observer: XY, target: XY, observe_range: float) -> bool:
    """Line of sight from a soldier to a person inside the fence."""
    return (layout.is_inside_fence(target)
            and math.dist(observer, target) <= observe_range
            and layout.line_of_sight(observer, target))


def loop_waypoints(route: Sequence[XY]) -> List[XY]:
    """Waypoints of a closed patrol loop; a two-point route is walked back and forth."""
    pts = list(route)
    return pts + [pts[0]]


def pursuit_step(pose: XY, path: Sequence[XY], seg: int, lookahead: float,
                 speed: float) -> Tuple[XY, int, bool]:
    """Velocity towards the next path point. Returns (velocity, segment, finished)."""
    while seg < len(path) - 2 and math.dist(pose, path[seg + 1]) < lookahead:
        seg += 1
    goal = path[min(seg + 1, len(path) - 1)]
    d = math.dist(pose, goal)
    if seg >= len(path) - 2 and d < 0.3:
        return (0.0, 0.0), seg, True
    v = min(speed, max(d * 2.0, 0.4))
    return ((goal[0] - pose[0]) / d * v, (goal[1] - pose[1]) / d * v), seg, False


def nearest_index(route: Sequence[XY], p: XY) -> int:
    return min(range(len(route)), key=lambda i: math.dist(route[i], p))


def pick_captive(captured: Dict[str, XY], near: XY, radius: float) -> Optional[str]:
    """Captured person closest to a reported position."""
    best = min(captured.items(), key=lambda kv: math.dist(kv[1], near), default=None)
    if best is None or math.dist(best[1], near) > radius:
        return None
    return best[0]


def reported_state(mode: str, at_post: bool) -> str:
    """What the soldier's state topic says.

    A soldier who holds a post is in patrol mode but walks nowhere, so the
    overlay would call him PATROL next to a marker that never moves. He reports
    at_post instead, the same word the operator reads on the status board.
    """
    return 'at_post' if at_post and mode == 'patrol' else mode


# -- holding a breach --------------------------------------------------------
#
# A person taken over by a soldier is no longer a threat, but the hole he came
# through is still a hole. A soldier is sent to stand inside the fence in front
# of the breach, facing out; after seal_s seconds of holding it, the breach
# counts as sealed and nobody else gets in that way. That is the second half of
# the end state of a mission: the intruder isolated and the breach taken over by
# a human.
#
# The hand-over comes first, though. Interception without a soldier to take the
# person over is worth nothing, so a number of soldiers is kept free for that:
# a breach is only given a holder while more than `rezerva` soldiers stay free,
# and when a hand-over finds nobody free at all, a holder is called back.

def breaches_to_hold(crossed: Sequence[str], held: Sequence[str]) -> List[str]:
    """Breaches that were crossed and nobody is standing on, in the order crossed.

    A sealed breach keeps its holder: he is the reason it is sealed, and walking
    away from it would open it again.
    """
    out: List[str] = []
    for b in crossed:
        if b not in held and b not in out:
            out.append(b)
    return out


def breach_watch_post(side: str, start: float, end: float, fence_min: XY, fence_max: XY,
                      standoff: float, objective: XY) -> XY:
    """Where a soldier stands to hold a breach: inside the fence, beside the gap.

    Not in it. Two people a metre apart are one cluster of points to the lidar, so a
    soldier standing in the gap takes the detections of everybody who comes through:
    his own track is dragged onto the intruder, while the track the fence sensor opened
    for that intruder stays behind on the fence line, where it is not even inside the
    base, and dies there. The task was given that track, so it waits for a hostile
    target that no longer exists.

    He therefore steps aside, to the far side of the gap from the objective: he still
    covers it, and nobody walking through to the depot passes within reach of him.
    """
    middle = (start + end) / 2.0
    half = abs(end - start) / 2.0 + standoff
    if side in ('north', 'south'):
        y = fence_max[1] - standoff if side == 'north' else fence_min[1] + standoff
        return (middle + (half if objective[0] < middle else -half), y)
    x = fence_max[0] - standoff if side == 'east' else fence_min[0] + standoff
    return (x, middle + (half if objective[1] < middle else -half))


def can_send_holder(free: int, rezerva: int) -> bool:
    """Whether a soldier can be spared for a breach, keeping `rezerva` for hand-overs."""
    return free > max(0, rezerva)


def holder_to_recall(holders: Sequence[str], breach_of: Dict[str, str],
                     sealed: Sequence[str]) -> Optional[str]:
    """Which holder is pulled off a breach when a hand-over has nobody else.

    One standing on a breach that already counts as sealed goes first: that hole
    is plugged and stays plugged for as long as the mission needs it, while the
    person waiting in the open is not in anybody's hands yet. Failing that, the
    last one sent goes, because his breach is the one least far along.
    """
    if not holders:
        return None
    for h in holders:
        if breach_of.get(h, '') in sealed:
            return h
    return holders[-1]


def nearest_breach(centres: Dict[str, XY], point: XY, radius: float) -> Optional[str]:
    """Which breach somebody came through, from where he was first seen.

    The fence sensor says it directly, but it only runs with the full perception:
    in the measured runs the detection is emulated and the sensor is left out. The
    base still knows where he got in, because it has tracked him from the moment he
    appeared, and he appeared at the fence. Nothing closer than `radius` to a
    breach: somebody who turns up in the middle of the base came in some other way,
    and no soldier is sent to guard a guess.
    """
    aproape = [(math.dist(point, c), n) for n, c in centres.items() if math.dist(point, c) <= radius]
    return min(aproape)[1] if aproape else None
