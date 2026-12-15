"""Geometry and timeline of the reinforcement team that comes from outside.

At least one confirmed intruder inside the fence raises the alarm. A van drives
in along the county road and the access road and stops in front of the main
gate; a team of soldiers dismounts and walks in line towards the detention
building; two scouting robots drive around the outside of the fence, one each
way, to find the breaches the intruders came through, report them and have one
soldier each hold a breach until it is sealed. A sealed breach lets nobody
through any more.

The functions here are pure: no ROS, no Gazebo. The node
(reinforcement_node.py) keeps the clock and the topics, these keep the
geometry, so both can be read and tested on their own.

The outside of the fence is treated as one loop: a point on it is a single
number s, the metres walked anticlockwise from the south-west corner at a
fixed standoff from the fence. Everything the scouts do is then arithmetic on
s, which is why their search needs no map and no planner.
"""

from __future__ import annotations

import math
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

XY = Tuple[float, float]

# Phases of the reinforcement, in the order they happen.
IDLE = 'idle'             # no alarm: the team is not called
INBOUND = 'inbound'       # the van is driving in
DISMOUNT = 'dismount'     # the van has stopped, the team gets out
ADVANCE = 'advance'       # the soldiers walk to their places
DONE = 'done'             # every breach that was found is sealed


class Walker:
    """Somebody on foot or on wheels, following a few waypoints at a given speed."""

    def __init__(self, name: str, position: XY, speed: float) -> None:
        self.name = name
        self.position = position
        self.speed = speed
        self.path: List[XY] = []
        self.heading = 0.0
        self.job = ''                      # what he is doing, for the overlay

    def send(self, path: List[XY]) -> None:
        self.path = list(path)

    @property
    def goal(self) -> Optional[XY]:
        return self.path[-1] if self.path else None

    def arrived(self, tol: float) -> bool:
        return not self.path or (len(self.path) == 1
                                 and math.dist(self.position, self.path[0]) <= tol)

    def step(self, dt: float) -> None:
        """Walks dt seconds along the waypoints left, dropping each as it is reached."""
        left = self.speed * dt
        while self.path and left > 1e-9:
            dx = self.path[0][0] - self.position[0]
            dy = self.path[0][1] - self.position[1]
            d = math.hypot(dx, dy)
            if d < 1e-6:
                if len(self.path) > 1:
                    self.path.pop(0)
                    continue
                return
            self.heading = math.atan2(dy, dx)
            if left >= d:
                self.position = self.path[0]
                left -= d
                if len(self.path) > 1:
                    self.path.pop(0)
                else:
                    return
            else:
                self.position = (self.position[0] + dx / d * left,
                                 self.position[1] + dy / d * left)
                return


def loop_length(fence_min: XY, fence_max: XY, standoff: float) -> float:
    """Length of the walk around the outside of the fence, at standoff from it."""
    w = (fence_max[0] - fence_min[0]) + 2.0 * standoff
    h = (fence_max[1] - fence_min[1]) + 2.0 * standoff
    return 2.0 * (w + h)


def loop_point(s: float, fence_min: XY, fence_max: XY, standoff: float) -> XY:
    """The point s metres along the outside loop, anticlockwise from the
    south-west corner: east along the south side first, then north, west, south."""
    x0, y0 = fence_min[0] - standoff, fence_min[1] - standoff
    x1, y1 = fence_max[0] + standoff, fence_max[1] + standoff
    w, h = x1 - x0, y1 - y0
    s = s % (2.0 * (w + h))
    if s <= w:
        return (x0 + s, y0)
    s -= w
    if s <= h:
        return (x1, y0 + s)
    s -= h
    if s <= w:
        return (x1 - s, y1)
    return (x0, y1 - (s - w))


def loop_coordinate(p: XY, fence_min: XY, fence_max: XY, standoff: float) -> float:
    """Where a point beside the fence falls on the loop, by its nearest side."""
    x0, y0 = fence_min[0] - standoff, fence_min[1] - standoff
    x1, y1 = fence_max[0] + standoff, fence_max[1] + standoff
    w, h = x1 - x0, y1 - y0
    x = min(max(p[0], x0), x1)
    y = min(max(p[1], y0), y1)
    sides = (                               # (distance to the side, s on the loop)
        (abs(p[1] - y0), x - x0),                       # south
        (abs(p[0] - x1), w + (y - y0)),                 # east
        (abs(p[1] - y1), w + h + (x1 - x)),             # north
        (abs(p[0] - x0), 2.0 * w + h + (y1 - y)),       # west
    )
    return min(sides)[1]


def breach_outside(side: str, start: float, end: float, fence_min: XY, fence_max: XY,
                   standoff: float) -> XY:
    """The place a scout stands to report a breach: in front of its middle, outside."""
    middle = (start + end) / 2.0
    if side == 'north':
        return (middle, fence_max[1] + standoff)
    if side == 'south':
        return (middle, fence_min[1] - standoff)
    if side == 'east':
        return (fence_max[0] + standoff, middle)
    return (fence_min[0] - standoff, middle)


def scout_search(start_s: float, breach_s: Sequence[float], length: float,
                 anticlockwise: bool) -> Optional[Tuple[float, float]]:
    """The first breach a scout meets and how far it walks to it.

    Returns (s of that breach, metres walked), or None when there is no breach
    on its side of the base. Both scouts leave the same place and go opposite
    ways, so each finds the breach that is nearer the way it went, and the one
    with the shorter walk reports first: no search pattern and no map needed.
    """
    best = None
    for s in breach_s:
        walked = (s - start_s) % length if anticlockwise else (start_s - s) % length
        if best is None or walked < best[1]:
            best = (s, walked)
    return best


def line_abreast(centre: XY, heading: float, count: int, spacing: float) -> List[XY]:
    """count places side by side across the heading, centred on centre.

    Listed from the right of the heading to the left, so that the order is the
    same every time and a soldier keeps his place in the line between ticks."""
    if count <= 0:
        return []
    nx, ny = -math.sin(heading), math.cos(heading)
    first = -(count - 1) / 2.0
    return [(centre[0] + (first + i) * spacing * nx,
             centre[1] + (first + i) * spacing * ny) for i in range(count)]


def entity(name: str) -> str:
    """The name a body carries in Gazebo, from the name it carries on the board.

    Gazebo transport is stricter about topic names than a call sign is: INT-1 on the
    operator's board is int1 in the world, so that /actor/int1/cmd_vel is a topic that
    certainly exists wherever this runs.
    """
    return ''.join(c for c in name.lower() if c.isalnum())


def gate_stop(fence_min: XY, gate_from: float, gate_to: float, standoff: float) -> XY:
    """Where the van stops: on the access road, in front of the middle of the closed gate."""
    return ((gate_from + gate_to) / 2.0, fence_min[1] - 2.0 * standoff)


# Half the length of the van's body (the pickup mesh is 5.66 m long, see vehicles.py).
# The van drives up the access road nose first, so its own origin has to stop this far
# short of the point in front of the gate, or the nose would be inside the closed gate.
VAN_HALF_LENGTH = 2.83


def van_park(stop: XY, half_length: float = VAN_HALF_LENGTH) -> XY:
    """Where the van's origin stops, so that its nose is at the point in front of the gate."""
    return (stop[0], stop[1] - half_length)


def dismount_places(park: XY, count: int, spacing: float,
                    back: float = VAN_HALF_LENGTH + 0.5) -> List[XY]:
    """Where the team lines up behind the van, across the road, facing the gate.

    park is where the van's origin stands, so back has to clear half its body first."""
    return line_abreast((park[0], park[1] - back), math.pi / 2.0, count, spacing)


def route_progress(route: Sequence[XY], travelled: float) -> Tuple[XY, float]:
    """Where something is after travelling along a polyline, and the heading there."""
    if not route:
        return (0.0, 0.0), 0.0
    if len(route) == 1:
        return route[0], 0.0
    left = max(0.0, travelled)
    for a, b in zip(route, route[1:]):
        leg = math.dist(a, b)
        if leg <= 1e-9:
            continue
        if left <= leg:
            k = left / leg
            return (a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k), \
                math.atan2(b[1] - a[1], b[0] - a[0])
        left -= leg
    a, b = route[-2], route[-1]
    return route[-1], math.atan2(b[1] - a[1], b[0] - a[0])


def route_speed(route: Sequence[XY], seconds: float) -> float:
    """Speed that covers the whole route in the given seconds (the van is asked to
    arrive at the gate at a set second, not to drive at a set speed)."""
    if seconds <= 0.0:
        return 0.0
    return sum(math.dist(a, b) for a, b in zip(route, route[1:])) / seconds


def chase(position: XY, goal: XY, speed: float, gain: float = 1.5) -> XY:
    """World-frame velocity that walks somebody from where he is onto where he should be.

    The actor in Gazebo is driven by a velocity, not placed, so it drifts away from the
    geometry the node keeps. This pulls it back: the node stays the one that decides where
    the man is, and the body in the world follows it.
    """
    dx, dy = goal[0] - position[0], goal[1] - position[1]
    d = math.hypot(dx, dy)
    if d < 1e-3:
        return (0.0, 0.0)
    v = min(speed, gain * d)
    return (dx / d * v, dy / d * v)


def drive_to(pose: Tuple[float, float, float], goal: XY, max_v: float, max_w: float,
             gain_v: float = 1.2, gain_w: float = 2.5, stop_m: float = 0.2) -> Tuple[float, float]:
    """Forward speed and turn rate that take a differential drive vehicle to a point.

    It turns towards the point and drives as much of its speed as it is facing it: wide of
    the mark it turns almost on the spot, in line with it it drives straight. Returns zero
    once it is there, so a vehicle that has arrived stands still instead of hunting.
    """
    x, y, yaw = pose
    dx, dy = goal[0] - x, goal[1] - y
    d = math.hypot(dx, dy)
    if d <= stop_m:
        return (0.0, 0.0)
    err = math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw))
    w = max(-max_w, min(max_w, gain_w * err))
    v = max(0.0, math.cos(err)) * max(-max_v, min(max_v, gain_v * d))
    return (v, w)


def outside_fence(p: XY, fence_min: XY, fence_max: XY, margin: float = 0.0) -> bool:
    """True when a point is outside the fence by more than margin."""
    return (p[0] < fence_min[0] - margin or p[0] > fence_max[0] + margin
            or p[1] < fence_min[1] - margin or p[1] > fence_max[1] + margin)


def fence_crossing(path: Sequence[XY], fence_min: XY, fence_max: XY) -> float:
    """Metres along a route at which it crosses the fence into the base.

    An intruder's route starts outside, at his breach, so this is where he gets in.
    A breach sealed before he reaches it stops him here: the emulator does not let him
    walk past this point, which is what "nobody gets through it any more" means in metres.
    """
    def inside(p: XY) -> bool:
        return (fence_min[0] <= p[0] <= fence_max[0]
                and fence_min[1] <= p[1] <= fence_max[1])

    s = 0.0
    for a, b in zip(path, path[1:]):
        if inside(a):
            return s
        d = math.dist(a, b)
        if d > 0.0 and inside(b):
            lo, hi = 0.0, 1.0
            for _ in range(30):                     # the crossing is between lo (out) and hi (in)
                mid = (lo + hi) / 2.0
                p = (a[0] + (b[0] - a[0]) * mid, a[1] + (b[1] - a[1]) * mid)
                lo, hi = (lo, mid) if inside(p) else (mid, hi)
            return s + d * hi
        s += d
    return s


def walk_limit(route_length: float, s: float, s_fence: float, sealed: Iterable[str],
               breach: str, standoff: float = 0.5) -> float:
    """How far along his route an intruder may walk.

    All of it, unless the breach he came for was sealed while he was still outside it:
    then he walks up to it and no further, stopping standoff short of the fence so that
    he stands in front of the breach instead of in the gap. Somebody already inside when
    it is sealed keeps walking: sealing a breach shuts the way in, it does not teleport
    the people who used it back out.
    """
    if breach in sealed and s < s_fence:
        return max(0.0, s_fence - standoff)
    return route_length


def sealed_breaches(held_since: Dict[str, float], now: float, seal_s: float) -> List[str]:
    """Breaches a soldier has been holding long enough for them to be sealed."""
    return sorted(n for n, since in held_since.items() if now - since >= seal_s)
