"""The decision and the allocator have to believe the same about how fast a UGV drives."""
import pathlib
import re

REPO = pathlib.Path(__file__).resolve().parents[2]


def test_the_decision_assumes_the_planning_speed_of_the_allocator():
    nod = (REPO / 'p3/noduri/misiune.py').read_text(encoding='utf-8')
    yaml = (REPO / 'perimeter_defense/config/perimeter_defense.yaml').read_text(encoding='utf-8')
    decizie = float(re.search(r"p\('viteza_planificare', ([\d.]+)\)", nod)[1])
    alocator = float(re.search(r'^ +planning_speed: ([\d.]+)', yaml, re.M)[1])
    assert decizie == alocator
