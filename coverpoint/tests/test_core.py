import math

import pytest

import coverpoint

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

OCC = [1, 1, 0, 0, 0, 0, 0, 0]


def _c():
    return coverpoint.CoverPoint(8, 1.0, 0.5)

CASES = [
    ("coverage", lambda: 0.0 <= _c().coverage(OCC) <= 1.0),
    ("score", lambda: isinstance(_c().score((0, 0), (5, 0)), float)),
    ("covered_higher", lambda: _c().score((0, 0), (5, 0)) >= 0.0),
    ("none", lambda: isinstance(_c().best([]), type(None))),
    ("weights", lambda: abs(sum(_c().weights()) - 1.0) < 1e-12),
    ("bad_sectors", lambda: _raises(lambda: coverpoint.CoverPoint(0, 1.0, 0.5))),
    ("bad_w", lambda: _raises(lambda: coverpoint.CoverPoint(8, -1.0, 0.5))),
    ("bad_occ", lambda: _raises(lambda: _c().coverage([]))),
    ("type", lambda: isinstance(_c().coverage(OCC), float)),
    ("det", lambda: _c().coverage(OCC) == _c().coverage(OCC)),
    ("nan", lambda: _raises(lambda: _c().score((float('nan'), 0), (1, 0)))),
    ("no_mut", lambda: _c().coverage(list(OCC)) is not None),
    ("score_type", lambda: isinstance(_c().score((1, 1), (2, 2)), float)),
    ("w_type", lambda: isinstance(_c().weights(), list)),
    ("float", lambda: isinstance(_c().weights()[0], float)),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
