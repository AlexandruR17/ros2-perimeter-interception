"""Two questions a step asks about somebody who is still moving.

  urmas()    the track of a task is gone: which track is the same person now?
  Asezare    the UGV is in the block position and has stopped there: since when?

Pure module, no ROS: tested in p3/test/test_urmarire.py.
"""
from __future__ import annotations

import math
from typing import Dict, Iterable, Optional, Tuple

XY = Tuple[float, float]


def urmas(ultima: Optional[XY], ostili: Dict[int, XY], ocupate: Iterable[int],
          raza_m: float) -> Optional[int]:
    """The track that took over the one that has just disappeared, or None.

    The tracker merges the lidar track of a person into the alert that announced
    him, at the moment the IFF finds him hostile. The alert keeps its number and
    the lidar track is deleted, so a task bound to the lidar track is left with a
    number that no longer exists, while the person is where he was.

    ultima   the last position of the track that disappeared
    ostili   the hostile tracks of the same message, with their positions
    ocupate  the tracks that belong to other tasks: never taken over
    """
    if ultima is None:
        return None
    ocupate = set(ocupate)
    aproape = [(math.dist(p, ultima), i) for i, p in ostili.items()
               if i not in ocupate and math.dist(p, ultima) <= raza_m]
    return min(aproape)[1] if aproape else None


class Asezare:
    """The UGV holds the block position once it is in it and has stopped.

    Until then the intruder is still walking, and a position reached for an
    instant may be gone a second later. What counts is the same as before, in
    position and stopped, asked at the same moment. marja is the time margin at the
    start of the stretch that is held, not at its end.
    """

    def __init__(self):
        self.marja = None

    def actualizeaza(self, in_pozitie: bool, oprit: bool, marja) -> bool:
        if not in_pozitie:
            self.marja = None
            return False
        if self.marja is None:
            self.marja = marja
        return oprit
