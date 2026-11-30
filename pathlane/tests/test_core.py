import math

import pytest

import pathlane

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

def _p():
    return pathlane.PathLane(2, 1.0)

CASES = [
    ("link", lambda: isinstance(_p().link((0, 0), (0, 1), 1.0), bool)),
    ("path", lambda: (lambda p: (p.link((0, 0), (0, 1), 1.0), isinstance(p.shortest((0, 0), (0, 1)), list))[1])(_p())),
    ("cost", lambda: (lambda p: (p.link((0, 0), (0, 1), 2.0), p.distance((0, 0), (0, 1)), abs(p.distance((0, 0), (0, 1)) - 2.0))[2] < 1e-9)(_p())),
    ("unreachable", lambda: _p().shortest((0, 0), (1, 0)) is None),
    ("change", lambda: (lambda p: (p.link((0, 0), (0, 1), 1.0), p.link((1, 0), (1, 1), 1.0), isinstance(p.shortest((0, 0), (1, 1)), list))[2])(_p())),
    ("bad_lanes", lambda: _raises(lambda: pathlane.PathLane(0, 1.0))),
    ("bad_cost", lambda: _raises(lambda: _p().link((0, 0), (0, 1), -1.0))),
    ("bad_lane", lambda: _raises(lambda: _p().link((9, 0), (0, 1), 1.0))),
    ("type", lambda: isinstance(_p().link((0, 0), (0, 1), 1.0), bool)),
    ("det", lambda: (lambda p: (p.link((0, 0), (0, 1), 1.0), p.shortest((0, 0), (0, 1))))(_p()) == (lambda p: (p.link((0, 0), (0, 1), 1.0), p.shortest((0, 0), (0, 1))))(_p())),
    ("nan", lambda: _raises(lambda: _p().link((0, 0), (0, 1), float('nan')))),
    ("no_mut", lambda: _p().link((0, 0), (0, 1), 1.0) is not None),
    ("dist_type", lambda: (lambda p: (p.link((0, 0), (0, 1), 1.0), isinstance(p.distance((0, 0), (0, 1)), float))[1])(_p())),
    ("nodes", lambda: isinstance(_p().nodes(), int)),
    ("float", lambda: isinstance(_p().change_cost(), float)),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
