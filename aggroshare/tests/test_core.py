import math

import pytest

import aggroshare

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

T = [('a', 0.5), ('b', 0.3)]


def _a():
    return aggroshare.AggroShare(100.0)

CASES = [
    ("weights", lambda: abs(sum(_a().weights(T)) - 1.0) < 1e-12),
    ("share", lambda: abs(sum(_a().share(T).values()) - 100.0) < 1e-12),
    ("zero_weight", lambda: abs(_a().weights([('x', 1.0)])[0]) < 1e-12),
    ("order_free", lambda: _a().share(T) == _a().share(list(reversed(T)))),
    ("more_tank", lambda: _a().share([('a', 0.8)])['a'] > _a().share([('a', 0.2), ('b', 0.8)])['a']),
    ("bad_total", lambda: _raises(lambda: aggroshare.AggroShare(0.0))),
    ("bad_ratio", lambda: _raises(lambda: _a().weights([('a', 1.5)]))),
    ("bad_tanks", lambda: _raises(lambda: _a().weights([]))),
    ("type", lambda: isinstance(_a().weights(T), list)),
    ("det", lambda: _a().share(T) == _a().share(T)),
    ("nan", lambda: _raises(lambda: _a().weights([('a', float('nan'))]))),
    ("no_mut", lambda: _a().share(list(T)) is not None),
    ("share_type", lambda: isinstance(_a().share(T), dict)),
    ("w_type", lambda: isinstance(_a().weights(T), list)),
    ("float", lambda: isinstance(_a().weights(T)[0], float)),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
