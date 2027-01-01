"""When a robot that was told to drive is not driving."""
import math
from typing import Optional, Tuple

XY = Tuple[float, float]
Pose = Tuple[float, float, float]


class Standstill:
    """Seconds a robot has neither moved nor turned while its goal is somewhere else.

    The goals of a chase replace one another several times a second, and every new one
    starts Nav2 over: its progress checker and its recovery behaviours never run. A robot
    that came to rest 0.3 m from a wall, where the controller refuses to turn on the spot
    because a corner of the footprint would touch, stood there for 19 s with a valid path.
    Turning counts as moving: a robot turns round before it sets off.
    """

    def __init__(self, moved_m: float, turned_rad: float, goal_m: float, gap_s: float = 1.0):
        self.moved_m, self.turned_rad = moved_m, turned_rad
        self.goal_m, self.gap_s = goal_m, gap_s
        self.reset()

    def reset(self) -> None:
        self.anchor: Optional[Pose] = None
        self.since = self.seen = -math.inf

    def update(self, pose: Optional[Pose], goal: XY, now: float) -> float:
        """The pose at `now`, on the way to `goal`. A goal this close, or a gap in the calls
        (the robot had nothing to do in between), starts the count again."""
        if pose is None or math.dist(pose[:2], goal) <= self.goal_m:
            self.reset()
            return 0.0
        a = self.anchor
        if (a is None or now - self.seen > self.gap_s
                or math.dist(pose[:2], a[:2]) > self.moved_m
                or abs(math.remainder(pose[2] - a[2], math.tau)) > self.turned_rad):
            self.anchor, self.since = pose, now
        self.seen = now
        return now - self.since
