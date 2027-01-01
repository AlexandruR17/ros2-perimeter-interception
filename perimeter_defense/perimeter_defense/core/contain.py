"""Contain mode (P1 mission): the UGV never captures.

The engaged UGV places itself between the intruder and the objective, at
about block_standoff metres in front of him (never closer than
min_distance), warns him by loudspeaker and keeps visual contact once he
stops or turns away, until a soldier takes over. This module holds the
geometry and the small state machines of that behaviour, without ROS, so
that they can be tested with pytest:

- block_point: where the UGV has to stand, on the intruder's way to the
  objective;
- should_warn, walk_in_time: whether the loudspeaker may start now, or the
  UGV has to drive into his way first;
- retreat_to: how far a UGV that came too close pulls back before it walks
  round to the block point;
- in_block_position: the UGV is in front of the intruder (within
  contact_distance and inside the cone around the intruder's way);
- keep_distance: pushes a goal back so that it is never closer than
  min_distance to the intruder;
- ComplianceWatch: the intruder complied (stopped, or walking away from
  the objective) for comply_time seconds;
- LinkMonitor: radio link with hysteresis (lost after lost_after s without
  fixes, restored after restore_after s of continuous fixes);
- SearchMemory: last known position of an engaged track that vanished,
  reacquired by a new track nearby, given up after a timeout.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Dict, Optional, Sequence, Tuple

XY = Tuple[float, float]


def _unit(dx: float, dy: float) -> Optional[XY]:
    n = math.hypot(dx, dy)
    return (dx / n, dy / n) if n > 1e-6 else None


def point_on_path(path: Sequence[XY], distance: float) -> XY:
    """Point at the given distance along a polyline (its end if shorter)."""
    if not path:
        raise ValueError('empty path')
    left = max(0.0, distance)
    for a, b in zip(path, path[1:]):
        seg = math.dist(a, b)
        if seg >= left and seg > 1e-9:
            f = left / seg
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        left -= seg
    return path[-1]


def block_point(path: Sequence[XY], standoff: float, min_distance: float) -> XY:
    """Where the UGV blocks an intruder walking along path (path[0] is the
    intruder, path[-1] the objective): standoff metres along the path, at
    least min_distance from him. If the objective is closer than that, the
    UGV stands on the objective."""
    d = max(standoff, min_distance)
    return point_on_path(path, d)


def path_length(path: Sequence[XY]) -> float:
    """Length of a polyline, in metres."""
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def walk_in_time(robot: XY, intruder: XY, velocity: XY, min_distance: float) -> float:
    """Seconds until he is closer to the UGV than min_distance, if he keeps
    walking as he walks now; infinite when he is not closing on it."""
    u = _unit(robot[0] - intruder[0], robot[1] - intruder[1])
    if u is None:
        return 0.0
    closing = velocity[0] * u[0] + velocity[1] * u[1]
    if closing <= 0.05:
        return math.inf
    return max(0.0, (math.dist(robot, intruder) - min_distance) / closing)


def should_warn(in_front: bool, walk_in_s: float, intruder_eta_s: float,
                block_eta_s: float, lead_s: float) -> bool:
    """Whether the loudspeaker warning may start now.

    A warned intruder stops where he stands. Warned from the flank, he stops
    with the UGV beside him and himself between it and the block point: in a
    narrow place between buildings there is no room to walk around him, the
    block position is never taken and the task times out. So the UGV speaks
    when it is in his way, and otherwise drives first and speaks after.

    Two exceptions, both about stopping him while there is still time:

    - he is walking into the UGV and would be closer than the minimum distance
      in lead_s: no block counts at that range, and he gets there whatever the
      UGV does, so he is stopped at arm's length instead;
    - he would reach the objective before the UGV reaches the block point, with
      less than lead_s to spare: stopping him where he stands beats losing the
      objective.
    """
    return in_front or walk_in_s <= lead_s or intruder_eta_s <= block_eta_s + lead_s


def retreat_to(positioned: bool, min_distance: float, contact_distance: float,
               goal_tolerance: float = 0.35) -> float:
    """How far from the intruder a UGV that came closer than min_distance has to
    pull back, on the bearing it came from.

    In front of him it only steps back to min_distance and keeps the block. Out of
    his way (he hid and reappeared beside it, or he walked into the UGV that was
    guarding the objective) it has to walk round him afterwards, and for that it
    first needs room: pulling back by a few centimetres is a goal the navigation
    counts as already reached (goal_tolerance) and the robot stays where it is,
    beside him, until the task times out. It backs off to contact_distance, which
    is a drive of its own, and takes the block point from there.
    """
    room = min_distance + 0.3 if positioned else contact_distance
    return max(room, min_distance + goal_tolerance + 0.1)


def heading_point(path: Sequence[XY], look_ahead: float) -> XY:
    """The point the intruder is walking towards, look_ahead metres ahead
    along path; the cone of in_block_position is centred on it."""
    return point_on_path(path, look_ahead)


def in_block_position(robot: XY, intruder: XY, ahead: XY, contact_distance: float,
                      cone_half_angle_deg: float) -> bool:
    """The UGV is within contact_distance of the intruder and inside the cone
    of half angle cone_half_angle_deg around the direction intruder -> ahead."""
    if math.dist(robot, intruder) > contact_distance:
        return False
    to_robot = _unit(robot[0] - intruder[0], robot[1] - intruder[1])
    to_ahead = _unit(ahead[0] - intruder[0], ahead[1] - intruder[1])
    if to_robot is None or to_ahead is None:
        return True    # on top of him, or he is already at the objective
    cos = to_robot[0] * to_ahead[0] + to_robot[1] * to_ahead[1]
    return cos >= math.cos(math.radians(cone_half_angle_deg))


def keep_distance(goal: XY, intruder: XY, min_distance: float) -> XY:
    """Moves goal away from the intruder so that it is at least min_distance
    from him (on the same bearing)."""
    d = math.dist(goal, intruder)
    if d >= min_distance:
        return goal
    u = _unit(goal[0] - intruder[0], goal[1] - intruder[1]) or (1.0, 0.0)
    return (intruder[0] + u[0] * min_distance, intruder[1] + u[1] * min_distance)


def _distance_to_segment(p: XY, a: XY, b: XY) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    k = 0.0 if n == 0.0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.dist(p, (a[0] + k * dx, a[1] + k * dy))


def way_round(robot: XY, intruder: XY, goal: XY, clearance: float, radius: float,
              is_free: Callable[[XY], bool], step_deg: float = 50.0) -> XY:
    """The next point to drive to when the intruder stands between the robot and goal.

    The navigation does not know about him, so its path to the block point leads through
    him: a UGV that came up behind him drove at him, backed off to the minimum distance,
    and drove at him again until the time was up. If the straight way passes closer than
    `clearance` to him, this returns a point on the circle of `radius` around him, at most
    step_deg further round, on the side where the whole arc is free (the shorter one when
    both are). With no free side the goal comes back unchanged.
    """
    if _distance_to_segment(intruder, robot, goal) >= clearance:
        return goal
    start = math.atan2(robot[1] - intruder[1], robot[0] - intruder[0])
    end = math.atan2(goal[1] - intruder[1], goal[0] - intruder[0])

    def on_circle(a: float) -> XY:
        return (intruder[0] + radius * math.cos(a), intruder[1] + radius * math.sin(a))

    left = (end - start) % math.tau
    for sweep in sorted((left, left - math.tau), key=abs):
        n = max(1, math.ceil(abs(sweep) / math.radians(15.0)))
        if all(is_free(on_circle(start + sweep * i / n)) for i in range(1, n + 1)):
            step = math.copysign(min(abs(sweep), math.radians(step_deg)), sweep)
            return on_circle(start + step)
    return goal


def moving_away_speed(position: XY, velocity: XY, objective: XY) -> float:
    """Component of the velocity away from the objective (m/s, > 0 = away)."""
    u = _unit(position[0] - objective[0], position[1] - objective[1])
    if u is None:
        return 0.0
    return velocity[0] * u[0] + velocity[1] * u[1]


@dataclass
class ComplianceParams:
    stop_speed: float = 0.3      # m/s, below it the intruder counts as stopped
    away_speed: float = 0.2      # m/s, walking away from the objective at least this fast
    comply_time: float = 2.0     # s, the condition has to hold this long


class ComplianceWatch:
    """Per track: since when the intruder has been complying (stopped, or
    walking away from the objective). Any non compliant sample resets it."""

    def __init__(self, params: ComplianceParams = ComplianceParams()) -> None:
        self.p = params
        self._since: Dict[int, float] = {}

    def update(self, track_id: int, now: float, position: XY, velocity: XY, objective: XY) -> bool:
        speed = math.hypot(*velocity)
        ok = speed < self.p.stop_speed or \
            moving_away_speed(position, velocity, objective) >= self.p.away_speed
        if not ok:
            self._since.pop(track_id, None)
            return False
        since = self._since.setdefault(track_id, now)
        return now - since >= self.p.comply_time

    def forget(self, track_id: int) -> None:
        self._since.pop(track_id, None)


class LinkMonitor:
    """Radio link of one UGV, from the times its fixes (or heartbeats) arrive.

    lost when no fix came for lost_after seconds; once lost, restored only
    after restore_after seconds of fixes without a gap longer than
    lost_after (hysteresis, so that a flickering link does not make the UGV
    switch back and forth)."""

    def __init__(self, lost_after: float = 3.0, restore_after: float = 5.0) -> None:
        self.lost_after = lost_after
        self.restore_after = restore_after
        self.last_fix: Optional[float] = None
        self.lost = False
        self._streak_start: Optional[float] = None

    def on_fix(self, t: float) -> None:
        if self.last_fix is None or t - self.last_fix > self.lost_after:
            self._streak_start = t
        self.last_fix = t

    def update(self, now: float) -> bool:
        """Returns True while the link is lost."""
        if self.last_fix is None:
            return self.lost     # never heard: unknown, not declared lost
        if now - self.last_fix > self.lost_after:
            self.lost = True
            self._streak_start = None
        elif self.lost and self._streak_start is not None and \
                now - self._streak_start >= self.restore_after:
            self.lost = False
        return self.lost


@dataclass
class LastSeen:
    track_id: int
    position: XY
    time: float


class SearchMemory:
    """Engaged tracks that vanished (tracker deleted them, or they went LOST
    for good): where they were last seen and when. A new track appearing
    within reacquire_radius of that position before timeout is taken as the
    same intruder; after timeout the search is given up (the operator is
    alerted and a guard stays on the objective)."""

    def __init__(self, timeout: float = 20.0, reacquire_radius: float = 3.0) -> None:
        self.timeout = timeout
        self.radius = reacquire_radius
        self.entries: Dict[int, LastSeen] = {}

    def remember(self, track_id: int, position: XY, now: float) -> None:
        if track_id not in self.entries:
            self.entries[track_id] = LastSeen(track_id, position, now)

    def reacquire(self, position: XY) -> Optional[int]:
        """Old track id whose last position is within the radius, if any."""
        best = None
        for e in self.entries.values():
            d = math.dist(e.position, position)
            if d <= self.radius and (best is None or d < best[0]):
                best = (d, e.track_id)
        if best is None:
            return None
        del self.entries[best[1]]
        return best[1]

    def expired(self, now: float) -> list:
        """Entries whose search time is over (removed from the memory)."""
        out = [e for e in self.entries.values() if now - e.time >= self.timeout]
        for e in out:
            del self.entries[e.track_id]
        return out
