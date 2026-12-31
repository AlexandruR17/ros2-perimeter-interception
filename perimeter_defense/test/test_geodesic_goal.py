"""A goal inside a building (M4): the planning grid lifts it out."""

import numpy as np

from perimeter_defense.core.geodesic import GeodesicGrid

RES, ORIGIN = 0.5, (0.0, 0.0)
# The real base: container2 stands between x 25.0-27.0 and y 6.0-12.0 (zones.yaml).
BOX = ((25.0, 6.0), (27.0, 12.0))


def base_grid():
    rows, cols = int(30 / RES), int(40 / RES)
    occupied = np.zeros((rows, cols), dtype=bool)
    (x0, y0), (x1, y1) = BOX
    occupied[int(y0 / RES):int(y1 / RES), int(x0 / RES):int(x1 / RES)] = True
    return GeodesicGrid(occupied, RES, ORIGIN, 1)


def inside(p):
    (x0, y0), (x1, y1) = BOX
    return x0 <= p[0] <= x1 and y0 <= p[1] <= y1


def test_a_goal_in_the_open_is_left_alone():
    g = base_grid()
    assert g.free_point((22.5, 12.25)) == (22.5, 12.25)


def test_a_goal_inside_the_container_is_moved_out_of_it():
    """Where lup2 stood for fifty seconds while every plan was refused."""
    g = base_grid()
    out = g.free_point((25.5, 11.84))
    assert not inside(out)
    assert np.hypot(out[0] - 25.5, out[1] - 11.84) < 1.5     # out through the nearest wall
