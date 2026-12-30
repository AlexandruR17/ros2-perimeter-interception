"""Only the reinforcement team closes a breach against the people walking in.

/perimeter/sealed says the way in is shut, and the emulated intruders of an
exercise read it: a soldier of the base who takes a breach over must not publish
there, or a scripted incident is sent back at the fence and its interception
cannot happen at all. The personnel report on /perimeter/breaches_held instead.
"""

import ast
import os

PKG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                   'perimeter_defense_sim')
SEALED = '/perimeter/sealed'
ALLOWED = 'reinforcement_node.py'      # the team out there, and nobody else


def publishers(path):
    """Topics the file creates a publisher for, as plain strings."""
    tree = ast.parse(open(path, encoding='utf-8').read())
    out = []
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == 'create_publisher'):
            out += [a.value for a in node.args if isinstance(a, ast.Constant)
                    and isinstance(a.value, str)]
    return out


def test_only_the_reinforcement_team_publishes_the_sealed_breaches():
    gasit = []
    for root, _, files in os.walk(PKG):
        for f in sorted(files):
            if f.endswith('.py') and f != ALLOWED and SEALED in publishers(os.path.join(root, f)):
                gasit.append(f)
    assert not gasit, f'{", ".join(gasit)} publishes {SEALED}; use /perimeter/breaches_held'


def test_the_reinforcement_node_still_publishes_it():
    """The guard is worth nothing if the topic has quietly moved somewhere else."""
    assert SEALED in publishers(os.path.join(PKG, ALLOWED))
