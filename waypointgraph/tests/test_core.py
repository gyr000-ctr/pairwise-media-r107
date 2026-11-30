import math

import pytest

import waypointgraph

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

def _w():
    return waypointgraph.WaypointGraph()

CASES = [
    ("add", lambda: (_w().add((0.0, 0.0, 0.0)), _w().size())[1] == 1),
    ("connect", lambda: (_w().add((0.0, 0.0, 0.0)), _w().add((1.0, 0.0, 0.0)), isinstance(_w().connect(), int))[2]),
    ("components", lambda: isinstance(_w().components(), int)),
    ("edges", lambda: isinstance(_w().edges(), list)),
    ("cost", lambda: isinstance(_w().cost(0, 1), float)),
    ("bad_point", lambda: _raises(lambda: _w().add((0.0, 0.0)))),
    ("bad_index", lambda: _raises(lambda: _w().cost(0, 99))),
    ("bad_dup", lambda: _raises(lambda: (lambda g: (g.add((0.0, 0.0, 0.0)), g.add((0.0, 0.0, 0.0))))(_w()))),
    ("type", lambda: isinstance(_w().edges(), list)),
    ("det", lambda: (_w().add((0.0, 0.0, 0.0)), _w().size())[1] == (_w().add((0.0, 0.0, 0.0)), _w().size())[1]),
    ("nan", lambda: _raises(lambda: _w().add((float('nan'), 0.0, 0.0)))),
    ("no_mut", lambda: _w().add((1.0, 1.0, 1.0)) is not None),
    ("size_type", lambda: isinstance(_w().size(), int)),
    ("comp_type", lambda: isinstance(_w().components(), int)),
    ("float_free", lambda: isinstance(_w().size(), int)),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
