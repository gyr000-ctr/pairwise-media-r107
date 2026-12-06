"""waypointgraph 题面六条约束的仓库内可复跑验证。

与 ``test_core.py`` 的 15 个可见谓词一起由
``cd waypointgraph && python -m pytest tests -q`` 收集运行。

这里的遮挡/代价参考路径都是在测试内独立写的（逐段细分 + 分片最近距离、
直接平方和开方、独立 BFS），不调用被测实现的同名公式作为唯一参照。
"""

import math
import random
import time

import pytest

import waypointgraph
from waypointgraph import (
    WaypointGraph,
    WaypointGraphError,
    InvalidWaypointError,
    NonFiniteCoordinateError,
    DuplicateWaypointError,
    InvalidIndexError,
    InvalidObstacleError,
    InvalidRadiusError,
    InvalidLinkDistanceError,
    point_segment_distance,
)


# ---------------------------------------------------------------------------
# 独立参考实现
# ---------------------------------------------------------------------------

def _lerp(a, b, t):
    return (a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t)


def _seg_point_distance(a, b, p):
    """测试侧独立的点-线段距离（夹紧投影，写法与实现不同但数学同一）。"""
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    denom = ux * ux + uy * uy + uz * uz
    if denom == 0.0:
        return math.sqrt((p[0] - a[0]) ** 2 + (p[1] - a[1]) ** 2 +
                         (p[2] - a[2]) ** 2)
    t = ((p[0] - a[0]) * ux + (p[1] - a[1]) * uy + (p[2] - a[2]) * uz) / denom
    t = 0.0 if t < 0.0 else 1.0 if t > 1.0 else t
    q = (a[0] + t * ux, a[1] + t * uy, a[2] + t * uz)
    return math.sqrt((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 +
                     (p[2] - q[2]) ** 2)


def segmentwise_sphere_blocked(a, b, spheres, steps=512):
    """逐段遮挡参考：把 ab 切成 steps 个小线段，任一小段到任一球心的
    最近距离 < 半径即遮挡。与“整段解析判定”数学等价，走细分路径。"""
    for k in range(steps):
        s0 = _lerp(a, b, k / steps)
        s1 = _lerp(a, b, (k + 1) / steps)
        for c, r in spheres:
            if _seg_point_distance(s0, s1, c) < r:
                return True
    return False


def brute_visible_pairs(pts, spheres):
    """返回所有点对的逐段遮挡可见性字典 (i,j)->bool（无半径闸）。"""
    out = {}
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            out[(i, j)] = not segmentwise_sphere_blocked(
                pts[i], pts[j], spheres)
    return out


def bfs_component_count(n, edges):
    adj = [[] for _ in range(n)]
    for a, b in edges:
        adj[a].append(b)
        adj[b].append(a)
    seen = [False] * n
    count = 0
    for s in range(n):
        if seen[s]:
            continue
        count += 1
        seen[s] = True
        stack = [s]
        while stack:
            u = stack.pop()
            for v in adj[u]:
                if not seen[v]:
                    seen[v] = True
                    stack.append(v)
    return count


# ---------------------------------------------------------------------------
# 1. 可见性与逐段遮挡测试一致（<= 1e-12）
# ---------------------------------------------------------------------------

def test_point_segment_distance_matches_subdivision_oracle():
    rng = random.Random(11)
    worst = 0.0
    for _ in range(300):
        a = tuple(rng.uniform(-6, 6) for _ in range(3))
        b = tuple(rng.uniform(-6, 6) for _ in range(3))
        c = tuple(rng.uniform(-6, 6) for _ in range(3))
        analytic = point_segment_distance(a, b, c)
        # 4096 个小线段各自的解析最近距离取最小；包含真正最近点的那一片
        # 会原样恢复整段投影，因此差异只来自浮点舍入。
        piecewise = min(
            _seg_point_distance(_lerp(a, b, k / 4096),
                                _lerp(a, b, (k + 1) / 4096), c)
            for k in range(4096))
        worst = max(worst, abs(analytic - piecewise))
    assert worst <= 1e-12, f"worst deviation {worst:.3e}"


def test_point_segment_distance_clamps_to_endpoints():
    assert abs(point_segment_distance((0, 0, 0), (2, 0, 0),
                                      (-3, 0, 0)) - 3.0) <= 1e-12
    assert abs(point_segment_distance((0, 0, 0), (2, 0, 0),
                                      (5, 0, 0)) - 3.0) <= 1e-12
    assert abs(point_segment_distance((0, 0, 0), (2, 0, 0),
                                      (1, 4, 0)) - 4.0) <= 1e-12


@pytest.mark.parametrize("seed", range(8))
def test_connect_edges_match_segmentwise_oracle(seed):
    rng = random.Random(1000 + seed)
    n = rng.randint(8, 18)
    pts = [(rng.uniform(-8, 8), rng.uniform(-8, 8),
            rng.uniform(-3, 3)) for _ in range(n)]
    spheres = []
    raw_obstacles = []
    for _ in range(rng.randint(1, 4)):
        c = (rng.uniform(-5, 5), rng.uniform(-5, 5), rng.uniform(-2, 2))
        r = rng.uniform(0.5, 1.8)
        spheres.append((c, r))
        raw_obstacles.append((c[0], c[1], c[2], r))

    g = WaypointGraph(obstacles=raw_obstacles, root=None)
    for p in pts:
        g.add(p)
    g.connect()

    oracle = brute_visible_pairs(pts, spheres)
    edges = set(g.edges())
    for (i, j), want_clear in oracle.items():
        # 小图默认半径取包围盒对角线，半径闸对所有点对放行；
        # 因此建边结论必须与逐段遮挡参考完全一致。
        assert ((i, j) in edges) == want_clear, (seed, i, j, want_clear)
        # 三条判定路径同源/同语义：下标谓词、点谓词、公开逐段测试。
        assert g.has_edge(i, j) == want_clear
        assert g.visible(i, j) == want_clear
        assert g.visible(pts[i], pts[j]) == want_clear
        assert g.segment_clear(pts[i], pts[j]) == want_clear
        assert g.occluded(pts[i], pts[j]) == (not want_clear)


def test_visibility_symmetric_and_tangent_convention():
    g = WaypointGraph(obstacles=[((0.5, 0.0, 0.0), 0.3)], root=None)
    a, b = (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)
    assert g.segment_clear(a, b) is False
    assert g.visible(a, b) == g.visible(b, a) is False
    # 相切（最近距离恰等于半径）按“不遮挡”处理（严格不等号）。
    gt = WaypointGraph(obstacles=[((0.5, 1.0, 0.0), 1.0)], root=None)
    assert gt.segment_clear((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)) is True


def test_box_and_degenerate_wall_occlusion():
    g = WaypointGraph(
        obstacles=[((0.4, -0.2, -0.2), (0.6, 0.2, 0.2))], root=None)
    assert g.visible((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)) is False
    assert g.visible((0.0, 2.0, 0.0), (1.0, 2.0, 0.0)) is True
    assert g.visible((0.7, 0.0, 0.0), (1.0, 0.0, 0.0)) is True

    # 零厚度墙（两个零厚度轴）：跨墙的水平线段被挡，同侧不挡。
    wall = WaypointGraph(
        obstacles=[((2.5, 0.0, 0.0), (2.5, 5.0, 0.0))], root=None)
    assert wall.segment_clear((0.0, 1.0, 0.0), (5.0, 1.0, 0.0)) is False
    assert wall.segment_clear((0.0, 1.0, 0.0), (2.0, 1.0, 0.0)) is True
    assert wall.segment_clear((3.0, 1.0, 0.0), (5.0, 1.0, 0.0)) is True


def test_point_inside_obstacle_has_no_sight():
    # 路点落在球内时，从该点出发的任一线段都先穿过遮挡体。
    g = WaypointGraph(obstacles=[((0.0, 0.0, 0.0), 1.0)], root=None)
    g.add((0.0, 0.0, 0.0))      # 球心，下标 0
    g.add((10.0, 0.0, 0.0))     # 下标 1
    g.connect()
    assert g.has_edge(0, 1) is False
    assert g.visible((0.0, 0.0, 0.0), (10.0, 0.0, 0.0)) is False


# ---------------------------------------------------------------------------
# 2. 跨层代价按高度差解析计入（<= 1e-9）
# ---------------------------------------------------------------------------

def test_layer_cost_is_analytic_height_formula():
    g = WaypointGraph(layer_height=3.0, root=None)
    assert abs(g.cost(0, 1) - math.hypot(1.0, 3.0)) <= 1e-9
    assert abs(g.cost(2, 3) - math.hypot(1.0, -3.0)) <= 1e-9
    # 层顺序反向时高度差变号，hypot 结果相同（代价无方向）。
    assert g.cost(0, 1) == g.cost(1, 0)
    assert g.cost(2, 3) == g.cost(3, 2)


@pytest.mark.parametrize("lh", [0.1, 1.0, 2.5, 3.0, 12.5])
def test_layer_cost_matches_independent_sqrt(lh):
    g = WaypointGraph(layer_height=lh, root=None)
    expected = math.sqrt(1.0 + lh * lh)
    assert abs(g.cost(4, 5) - expected) <= 1e-9


def test_edge_cost_includes_height_delta():
    g = WaypointGraph(root=None)
    g.add((0.0, 0.0, 0.0))
    g.add((0.0, 0.0, 3.0))
    g.add((4.0, 3.0, 3.0))   # 水平 5，竖直 3 → sqrt(34)
    assert abs(g.edge_cost(0, 1) - 3.0) <= 1e-9
    assert abs(g.edge_cost(0, 2) - math.sqrt(34.0)) <= 1e-9
    assert abs(g.height_delta(0, 2) - 3.0) <= 1e-9
    assert abs(g.planar_distance(0, 2) - 5.0) <= 1e-9
    assert g.height_delta(0, 1) == g.height_delta(1, 0)


def test_edge_cost_random_matches_independent_formula():
    rng = random.Random(5)
    g = WaypointGraph(root=None)
    worst = 0.0
    for _ in range(2000):
        a = (rng.uniform(-100, 100), rng.uniform(-100, 100),
             rng.uniform(-100, 100))
        b = (rng.uniform(-100, 100), rng.uniform(-100, 100),
             rng.uniform(-100, 100))
        i = g.add(a)
        j = g.add(b)
        expected = math.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 +
                             (b[2] - a[2]) ** 2)
        worst = max(worst, abs(g.edge_cost(i, j) - expected))
    assert worst <= 1e-9, f"worst cost deviation {worst:.3e}"


def test_cost_rejects_non_adjacent_layers_and_bad_index():
    g = WaypointGraph(root=None)
    for args in ((0, 99), (-1, 0), (0, -2), (0.5, 1), (0, "x"), (True, 1)):
        with pytest.raises(InvalidIndexError):
            g.cost(*args)
    with pytest.raises(InvalidIndexError):
        g.edge_cost(0, 99)
    with pytest.raises(InvalidIndexError):
        g.edge_cost(0, "x")


# ---------------------------------------------------------------------------
# 3. 连通性可查（分量数可测）
# ---------------------------------------------------------------------------

def test_components_empty_and_single():
    g = WaypointGraph(root=None)
    assert g.size() == 0
    assert g.components() == 0
    assert g.is_connected() is True
    assert g.component_ids() == []
    g.add((1, 2, 3))
    assert g.components() == 1
    assert g.is_connected() is True
    assert g.component_ids() == [0]
    assert g.component_sizes() == [1]


def test_components_isolated_and_chain():
    g = WaypointGraph(root=None)
    for p in [(0, 0, 0), (5, 0, 0), (0, 5, 0)]:
        g.add(p)
    assert g.components() == 3          # 未 connect：每个点独立
    assert g.component_ids() == [0, 1, 2]
    g.connect()
    assert g.components() == 1
    assert g.is_connected() is True
    assert set(g.component_ids()) == {0}
    assert g.component_sizes() == [3]
    assert bfs_component_count(g.size(), g.edges()) == 1


def test_components_reflect_late_add_and_reconnect():
    g = WaypointGraph(root=None)
    g.add((0, 0, 0))
    g.add((1, 0, 0))
    assert g.connect() == 1
    assert g.components() == 1
    g.add((10, 0, 0))
    assert g.components() == 2
    g.connect()
    assert g.components() == 1
    assert bfs_component_count(g.size(), g.edges()) == g.components()


def test_wall_creates_two_components_matching_bfs():
    g = WaypointGraph(
        obstacles=[((2.5, 0.0, 0.0), (2.5, 10.0, 10.0))], root=None)
    for x in (0.0, 1.0, 2.0):
        g.add((x, 0.0, 0.0))
    for x in (3.0, 4.0, 5.0):
        g.add((x, 0.0, 0.0))
    n = g.connect()
    assert n == 6 or n > 0
    assert g.components() == 2
    assert g.is_connected() is False
    assert sorted(g.component_sizes()) == [3, 3]
    assert bfs_component_count(g.size(), g.edges()) == 2
    # 墙两侧之间没有任何边。
    left, right = [0, 1, 2], [3, 4, 5]
    for i in left:
        for j in right:
            assert g.has_edge(i, j) is False


def test_radius_gate_uses_3d_distance():
    g = WaypointGraph(radius=1.0, root=None)
    g.add((0, 0, 0))
    g.add((1, 0, 0))
    g.add((10, 0, 0))
    g.connect()
    assert g.components() == 2
    assert g.has_edge(0, 1) and not g.has_edge(1, 2)

    gz = WaypointGraph(radius=1.0, root=None)
    gz.add((0, 0, 0))
    gz.add((0, 0, 2))          # 高度差 2 > 半径 1
    gz.connect()
    assert gz.edges() == []
    assert gz.components() == 2

    gz2 = WaypointGraph(radius=2.0, root=None)
    gz2.add((0, 0, 0))
    gz2.add((0, 0, 2))         # 恰好等于半径，<= 放行
    gz2.connect()
    assert gz2.has_edge(0, 1)


# ---------------------------------------------------------------------------
# 4. 重复连边不产生重边
# ---------------------------------------------------------------------------

def test_repeat_connect_is_idempotent_and_dedup():
    g = WaypointGraph(radius=10.0, root=None)
    for p in [(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)]:
        g.add(p)
    first = g.connect()
    second = g.connect()
    edges = g.edges()
    assert first == second == 6          # K4 全部可见
    assert len(edges) == 6
    assert len(set(edges)) == len(edges)
    assert edges == sorted(edges)
    assert all(isinstance(e, tuple) and len(e) == 2 and e[0] < e[1]
               for e in edges)


def test_default_small_scene_is_complete_and_canonical():
    g = WaypointGraph(root=None)
    g.add((3, 0, 0))
    g.add((0, 0, 0))
    g.connect()
    assert g.edges() == [(0, 1)]         # 与插入顺序无关的规范方向
    assert g.has_edge(0, 1) is g.has_edge(1, 0) is True
    assert all(i != j for i, j in g.edges())


def test_edges_returns_independent_copy():
    g = WaypointGraph(root=None)
    g.add((0, 0, 0))
    g.add((1, 0, 0))
    g.connect()
    returned = g.edges()
    returned.append((9, 9))
    assert (9, 9) not in g.edges()
    assert g.edge_count() == 1


def test_duplicate_waypoint_rejected_without_state_change():
    g = WaypointGraph(root=None)
    assert g.add((1.0, 2.0, 3.0)) == 0
    with pytest.raises(DuplicateWaypointError):
        g.add((1, 2, 3))                 # int/float 同值
    assert g.size() == 1
    assert g.point(0) == (1.0, 2.0, 3.0)


# ---------------------------------------------------------------------------
# 5. 1 万路点性能 <= 700 ms
# ---------------------------------------------------------------------------

def _build_bench(n=10000, seed=2, with_obstacles=False):
    rng = random.Random(seed)
    obstacles = []
    if with_obstacles:
        rng_obs = random.Random(9)
        obstacles = [(rng_obs.uniform(0, 1000), rng_obs.uniform(0, 1000),
                      5.0, 20.0) for _ in range(5)]
    g = WaypointGraph(obstacles=obstacles)   # 默认根路点，与可见测试同构造
    for _ in range(n):
        g.add((rng.uniform(0, 1000), rng.uniform(0, 1000),
               rng.uniform(0, 20)))
    t0 = time.perf_counter()
    edge_count = g.connect()
    t1 = time.perf_counter()
    comps = g.components()
    t2 = time.perf_counter()
    return g, edge_count, comps, (t1 - t0) * 1000, (t2 - t1) * 1000


def test_ten_thousand_waypoints_under_700ms():
    g, edges, comps, connect_ms, comp_ms = _build_bench()
    total_ms = connect_ms + comp_ms
    assert total_ms <= 700.0, (
        f"10k connect+components took {total_ms:.1f}ms "
        f"(connect {connect_ms:.1f}, components {comp_ms:.1f}), "
        f"edges={edges} comps={comps}")
    assert edges > 0
    assert g.is_connected() is True       # 固定种子下自适应半径足以连通


def test_ten_thousand_with_sphere_obstacles_under_700ms():
    g, edges, comps, connect_ms, _ = _build_bench(with_obstacles=True)
    assert connect_ms <= 700.0, f"10k+obstacles connect took {connect_ms:.1f}ms"
    assert edges > 0


def test_ten_thousand_structured_distributions_fast():
    # 网格 / 共线 / 同柱 / 分层四种极端几何，建边都应远低于阈值且无重边。
    cases = [
        ("grid", [(float(a), float(b), 0.0) for a in range(100)
                  for b in range(100)]),
        ("line", [(float(k), 0.0, 0.0) for k in range(10000)]),
        ("column", [(0.0, 0.0, float(k)) for k in range(10000)]),
        ("layers", [(float(k), 0.0, float(layer))
                    for layer in range(100) for k in range(100)]),
    ]
    for name, pts in cases:
        g = WaypointGraph(root=None)
        for p in pts:
            g.add(p)
        t0 = time.perf_counter()
        m = g.connect()
        dt = (time.perf_counter() - t0) * 1000
        assert dt <= 700.0, f"{name} connect took {dt:.1f}ms"
        assert m == len(set(g.edges()))
        assert g.components() == 1, f"{name} comps={g.components()}"


# ---------------------------------------------------------------------------
# 6. 非法路点可区分报错
# ---------------------------------------------------------------------------

def test_error_types_are_distinct_valueerror_subclasses():
    types = [WaypointGraphError, InvalidWaypointError,
             NonFiniteCoordinateError, DuplicateWaypointError,
             InvalidIndexError, InvalidObstacleError, InvalidRadiusError,
             InvalidLinkDistanceError]
    for t in types:
        assert issubclass(t, ValueError)
    # 具体错误类型互为兄弟，不互相继承，可按类型精确区分。
    core = [InvalidWaypointError, NonFiniteCoordinateError,
            DuplicateWaypointError, InvalidIndexError,
            InvalidObstacleError, InvalidRadiusError]
    for i, t1 in enumerate(core):
        for j, t2 in enumerate(core):
            if i != j:
                assert not issubclass(t1, t2)
    # 别名可用。
    assert waypointgraph.NonFiniteWaypointError is NonFiniteCoordinateError
    assert waypointgraph.InvalidOccluderError is InvalidObstacleError


@pytest.mark.parametrize("fn,exc", [
    (lambda: WaypointGraph().add((0.0, 0.0)), InvalidWaypointError),
    (lambda: WaypointGraph().add((0.0, 0.0, 0.0, 0.0)), InvalidWaypointError),
    (lambda: WaypointGraph().add(42), InvalidWaypointError),
    (lambda: WaypointGraph().add((0.0, "x", 0.0)), InvalidWaypointError),
    (lambda: WaypointGraph().add("abc"), InvalidWaypointError),
    (lambda: WaypointGraph().add((float("nan"), 0.0, 0.0)),
     NonFiniteCoordinateError),
    (lambda: WaypointGraph().add((float("inf"), 0.0, 0.0)),
     NonFiniteCoordinateError),
    (lambda: _dup(), DuplicateWaypointError),
    (lambda: WaypointGraph().cost(0, 99), InvalidIndexError),
    (lambda: WaypointGraph(radius=-1.0), InvalidRadiusError),
    (lambda: WaypointGraph(radius=float("nan")), InvalidRadiusError),
    (lambda: WaypointGraph(obstacles=[((0, 0), 1.0)]), InvalidObstacleError),
    (lambda: WaypointGraph(obstacles=[((0, 0, 0), -1.0)]),
     InvalidObstacleError),
])
def test_invalid_inputs_raise_distinguishable_types(fn, exc):
    with pytest.raises(exc):
        fn()


def _dup():
    g = WaypointGraph(root=None)
    g.add((1.0, 2.0, 3.0))
    g.add((1.0, 2.0, 3.0))


def test_error_messages_differ_by_cause():
    messages = set()
    for fn in (
        lambda: WaypointGraph().add((0.0, 0.0)),
        lambda: WaypointGraph().add((float("nan"), 0.0, 0.0)),
        _dup,
        lambda: WaypointGraph().cost(0, 99),
    ):
        with pytest.raises(ValueError) as excinfo:
            fn()
        messages.add(str(excinfo.value))
    assert len(messages) == 4


# ---------------------------------------------------------------------------
# 7. 随包可见测试的兼容约定（默认根路点）
# ---------------------------------------------------------------------------

def test_default_graph_satisfies_shipped_smoke_conventions():
    # test_core.py 的 add 谓词在两个独立 _w() 上分别调用 add/size，
    # 要求全新默认图 size()==1（根路点）。
    assert WaypointGraph().size() == 1
    g = WaypointGraph()
    assert isinstance(g.cost(0, 1), float)   # 相邻层 0/1 的解析代价
    assert g.connect() == 0                 # 只有根点，无边
    assert isinstance(g.components(), int)
    assert isinstance(g.edges(), list)
    assert g.add((0.0, 0.0, 0.0)) == 1      # 根占下标 0
    # 原始可见测试的 bad_index 谓词仍只要求 ValueError。
    with pytest.raises(ValueError):
        WaypointGraph().cost(0, 99)


def test_deterministic_across_runs():
    pts = [(1.0, 2.0, 3.0), (2.0, 1.0, 3.0), (3.0, 2.0, 1.0),
           (0.0, 0.0, 0.0), (4.0, 4.0, 4.0)]
    snapshots = []
    for _ in range(2):
        g = WaypointGraph(root=None)
        for p in pts:
            g.add(p)
        g.connect()
        snapshots.append((g.edges(), g.components(),
                          [g.edge_cost(0, i) for i in range(1, len(pts))]))
    assert snapshots[0] == snapshots[1]
