import math

import pytest

import escortpath

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

P = [(0.0, 0.0), (10.0, 0.0)]
TH = [((5.0, 1.0), 2.0)]


def _e():
    return escortpath.EscortPath(3, 2.0)

CASES = [
    ("points", lambda: len(_e().points(P)) == 3),
    ("spacing", lambda: abs(math.dist(_e().points(P)[0], _e().points(P)[1]) - 5.0) < 1e-9),
    ("dodge", lambda: isinstance(_e().dodge(P, TH), list)),
    ("offset", lambda: _e().max_offset_of(_e().dodge(P, TH)) <= 2.0 + 1e-9),
    ("clear", lambda: _e().intersects([(0.0, 0.0), (10.0, 0.0)], TH) is True),
    ("bad_n", lambda: _raises(lambda: escortpath.EscortPath(0, 2.0))),
    ("bad_offset", lambda: _raises(lambda: escortpath.EscortPath(3, 0.0))),
    ("bad_path", lambda: _raises(lambda: _e().points([]))),
    ("type", lambda: isinstance(_e().points(P), list)),
    ("det", lambda: _e().points(P) == _e().points(P)),
    ("nan", lambda: _raises(lambda: _e().points([(float('nan'), 0.0), (1.0, 0.0)]))),
    ("no_mut", lambda: _e().dodge(list(P), list(TH)) is not None),
    ("dodge_type", lambda: isinstance(_e().dodge(P, TH), list)),
    ("bool_type", lambda: isinstance(_e().intersects(P, TH), bool)),
    ("float", lambda: isinstance(_e().max_offset_of(P), float)),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
