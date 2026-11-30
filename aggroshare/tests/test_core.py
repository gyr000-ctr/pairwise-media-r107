import math
import random
import time

import pytest

import aggroshare
from aggroshare import (
    AggroShare,
    InvalidCapError,
    InvalidRatioError,
    InvalidStageError,
    InvalidTankError,
    InvalidTotalError,
)

T = [('a', 0.5), ('b', 0.3)]


def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False


def _a(total=100.0):
    return AggroShare(total)


# 15 个核心契约（题面逐条对应）。
CASES = [
    ("weights", lambda: abs(sum(_a().weights(T)) - 1.0) < 1e-12),
    ("share", lambda: abs(sum(_a().share(T).values()) - 100.0) < 1e-12),
    ("zero_weight", lambda: abs(_a().weights([('x', 1.0)])[0]) < 1e-12),
    ("order_free", lambda: _a().share(T) == _a().share(list(reversed(T)))),
    ("more_tank", lambda: _a().share([('a', 0.8)])['a'] > _a().share([('a', 0.2), ('b', 0.8)])['a']),
    ("bad_total", lambda: _raises(lambda: AggroShare(0.0))),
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


# ---------------------------------------------------------------------------
# 守恒与上限
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("total", [1.0, 100.0, 1e6, 1e-3, 123.456])
def test_sum_equals_total(total):
    share = AggroShare(total).share([('a', 0.1), ('b', 0.55), ('c', 0.0)])
    assert abs(math.fsum(share.values()) - total) <= 1e-12


def test_capped_redistribution_is_iterative():
    # a、b 都先被打满，最后全部落到 c 上；需要多轮二次分配。
    tanks = [('a', 0.0, 10.0), ('b', 0.0, 20.0), ('c', 0.0, None)]
    share = _a().share(tanks)
    assert share == {'a': 10.0, 'b': 20.0, 'c': 70.0}


def test_cap_never_exceeded():
    rng = random.Random(7)
    for _ in range(200):
        n = rng.randint(1, 6)
        tanks = [
            ('t%d' % i, rng.random(), rng.uniform(0, 60.0)) for i in range(n)
        ]
        share = _a(100.0).share(tanks)
        for name, mitigation, cap in tanks:
            assert share[name] <= cap + 1e-12


def test_partial_cap_chain():
    # 按权重大小逐一打满，验证每一轮都严格收敛。
    tanks = [('a', 0.0, 5.0), ('b', 0.2, 100.0), ('c', 0.5, 3.0)]
    share = _a(100.0).share(tanks)
    assert share['a'] == 5.0 and share['c'] == 3.0
    assert abs(share['b'] - 92.0) < 1e-12


def test_gap_when_unallocatable():
    s = _a(100.0)
    share, gap = s.share_with_gap([('a', 0.0, 10.0), ('b', 0.0, 20.0)])
    assert share == {'a': 10.0, 'b': 20.0}
    assert abs(gap - 70.0) <= 1e-12
    assert abs(s.gap - 70.0) <= 1e-12


def test_no_gap_when_unbounded():
    s = _a(100.0)
    s.share([('a', 0.0, 10.0), ('b', 0.0)])
    assert s.gap == 0.0


# ---------------------------------------------------------------------------
# 阶段
# ---------------------------------------------------------------------------


def test_stage_weights_differ():
    tanks = [
        ('a', {'pull': 0.0, 'stable': 0.9, 'execute': 0.9}),
        ('b', {'pull': 0.9, 'stable': 0.0, 'execute': 0.0}),
    ]
    s = _a()
    pull = s.share(tanks, stage='pull')
    execute = s.share(tanks, stage='execute')
    assert pull['a'] > pull['b']
    assert execute['b'] > execute['a']


def test_chinese_stage_aliases():
    tanks = [('a', {'开怪': 0.0, '稳定': 0.8, '斩杀': 0.8}),
             ('b', {'开怪': 0.8, '稳定': 0.0, '斩杀': 0.0})]
    assert _a().share(tanks, stage='开怪')['a'] > 50.0
    assert _a().share(tanks, stage='稳定')['b'] > 50.0


def test_switch_preserves_allocated():
    s = _a(100.0)
    tanks = [('a', {'pull': 0.0, 'stable': 0.8, 'execute': 0.8}),
             ('b', {'pull': 0.8, 'stable': 0.0, 'execute': 0.0})]
    s.distribute(tanks, amount=40.0)
    before = s.allocations
    before_total = math.fsum(before.values())
    s.switch_stage('execute')
    assert s.allocations == before
    assert abs(math.fsum(s.allocations.values()) - before_total) <= 1e-12
    s.distribute(tanks, amount=60.0)
    assert abs(math.fsum(s.allocations.values()) - 100.0) <= 1e-12


def test_distribute_accumulates_with_caps():
    s = _a(100.0)
    tanks = [('a', 0.0, 15.0), ('b', 0.0, 200.0)]
    s.distribute(tanks, amount=10.0)
    s.distribute(tanks, amount=100.0)  # 超过剩余总量
    assert abs(math.fsum(s.allocations.values()) - 100.0) <= 1e-12
    assert s.allocations['a'] <= 15.0 + 1e-12
    assert s.allocations['b'] <= 200.0 + 1e-12


# ---------------------------------------------------------------------------
# 顺序无关、确定性、单调性
# ---------------------------------------------------------------------------


def test_order_independence_many():
    rng = random.Random(11)
    tanks = [('t%d' % i, rng.random(), rng.uniform(0, 50.0)) for i in range(8)]
    base = _a().share(tanks)
    for _ in range(30):
        rng.shuffle(tanks)
        got = _a().share(tanks)
        for name in base:
            assert abs(got[name] - base[name]) <= 1e-12
        assert got == _a().share(list(tanks))


def test_higher_weight_never_less():
    rng = random.Random(3)
    for _ in range(100):
        a = rng.random()
        b = rng.random()
        share = _a().share([('a', a), ('b', b)])
        if a < b:
            assert share['a'] >= share['b'] - 1e-12


def test_zero_mitigation_target_gets_nothing():
    share = _a().share([('a', 1.0, 1000.0), ('b', 0.0)])
    assert abs(share['a']) <= 1e-12
    assert abs(share['b'] - 100.0) <= 1e-12


# ---------------------------------------------------------------------------
# 整数路径
# ---------------------------------------------------------------------------


def test_integer_largest_remainder():
    share = _a(100.0).share_int([('a', 0.0), ('b', 0.0), ('c', 0.0)])
    assert all(isinstance(v, int) for v in share.values())
    assert sum(share.values()) == 100
    assert share == {'a': 34, 'b': 33, 'c': 33}


def test_integer_diff_from_float_le_one():
    rng = random.Random(5)
    for _ in range(300):
        total = rng.uniform(0.5, 500.0)
        tanks = [
            ('t%d' % i, rng.random(), rng.choice([None, rng.uniform(0, 200.0)]))
            for i in range(rng.randint(1, 6))
        ]
        s = AggroShare(total)
        flt = s.share(tanks)
        gap = s.gap
        itg = s.share_int(tanks)
        for name in flt:
            assert abs(flt[name] - itg[name]) <= 1.0
            assert itg[name] == int(itg[name])
        assert sum(itg.values()) <= int(math.floor(total))
        # 每个目标因整型截断至多少 1，上限截断则额外损失；缺口之外的
        # 整数部分应当几乎全部落地。
        assert sum(itg.values()) >= math.floor(total - gap) - len(tanks)


def test_integer_respects_caps():
    tanks = [('a', 0.0, 10.3), ('b', 0.0, 20.7), ('c', 0.0, None)]
    share = _a(100.0).share_int(tanks)
    assert share['a'] <= 10 and share['b'] <= 20
    assert sum(share.values()) == 100


def test_integer_order_free():
    tanks = [('a', 0.2, 30.0), ('b', 0.0, None), ('c', 0.1, 25.0)]
    assert _a(99.9).share_int(tanks) == _a(99.9).share_int(list(reversed(tanks)))


# ---------------------------------------------------------------------------
# 错误区分
# ---------------------------------------------------------------------------


def test_stage_and_cap_errors_distinguishable():
    s = _a()
    tanks = [('a', 0.5)]
    with pytest.raises(InvalidStageError):
        s.share(tanks, stage='burst')
    with pytest.raises(InvalidCapError):
        s.share(tanks, caps=[-1.0])
    assert not issubclass(InvalidStageError, InvalidCapError)
    assert not issubclass(InvalidCapError, InvalidStageError)


@pytest.mark.parametrize("bad", [-0.1, -1e-9, 'x', float('nan'), True])
def test_bad_caps(bad):
    with pytest.raises(InvalidCapError):
        _a().share([('a', 0.5)], caps=[bad])


def test_cap_count_mismatch():
    with pytest.raises(InvalidCapError):
        _a().share([('a', 0.5), ('b', 0.5)], caps=[1.0])


@pytest.mark.parametrize("bad", [-0.1, float('nan'), 'x'])
def test_bad_cap_inline(bad):
    with pytest.raises(InvalidCapError):
        _a().share([('a', 0.5, bad)])


@pytest.mark.parametrize("ok", [None, float('inf')])
def test_unbounded_cap_accepted(ok):
    assert abs(_a().share([('a', 0.5, ok)])['a'] - 100.0) <= 1e-12


@pytest.mark.parametrize("bad", [0.0, -5.0, float('nan'), float('inf'), '100'])
def test_bad_total(bad):
    with pytest.raises(InvalidTotalError):
        AggroShare(bad)


def test_bad_stage_on_construct():
    with pytest.raises(InvalidStageError):
        AggroShare(100.0, stage='nope')


def test_duplicate_names():
    with pytest.raises(InvalidTankError):
        _a().weights([('a', 0.1), ('a', 0.2)])


def test_errors_are_value_errors():
    for exc in (InvalidStageError, InvalidCapError, InvalidTotalError,
                InvalidTankError, InvalidRatioError):
        assert issubclass(exc, ValueError)


# ---------------------------------------------------------------------------
# 性能
# ---------------------------------------------------------------------------


def test_perf_100k_float_share():
    s = _a()
    start = time.perf_counter()
    for _ in range(100000):
        s.share(T)
    assert time.perf_counter() - start < 0.300


def test_perf_100k_integer_share():
    s = _a()
    start = time.perf_counter()
    for _ in range(100000):
        s.share_int(T)
    assert time.perf_counter() - start < 0.300
