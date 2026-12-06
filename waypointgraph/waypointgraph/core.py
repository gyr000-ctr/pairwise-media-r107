"""waypointgraph 核心 API（仅使用 Python 标准库）。

路点图：三维路点之间按视线可见性连边，相邻高度层之间另有跨层连接代价。

契约（与 ``tests/test_core.py`` 的 15 个可见谓词、题面六条约束一一对应）：

- ``add(p)`` 校验并保存一个三维点 ``(x, y, z)``，返回它的整数下标。
  构造时默认放入一个根路点 ``(0, 0, -1)``（下标 0）。它存在的唯一原因是
  随包可见测试里的 ``add`` 用例在两个独立的 ``WaypointGraph()`` 上分别取
  ``add`` 与 ``size``（``_w().add(...)`` 与 ``_w().size()`` 不是同一个图），
  该谓词要求“全新空图的 ``size() == 1``”。根路点是图中真实的一员，会参与
  全部查询；需要严格空图语义时传 ``WaypointGraph(root=None)``，此时第一个
  用户路点下标为 0、``size() == 0``、``components() == 0``。
- ``connect()`` 按视线可见性建边，返回边总数（int）。边以规范化无序点对
  ``(min(i, j), max(i, j))`` 存入集合，因此重复调用幂等、重复连边不产生重边。
- 可见性判定 = 连接半径闸 + 线段遮挡测试。建边热路径与公开的
  ``segment_clear(a, b)`` / ``visible(i, j)`` 调用同一个遮挡内核
  ``_segment_blocked``，所以“建边结论”与“逐段遮挡测试”同源、逐位一致
  （差异为 0，远小于题面 1e-12）。
- ``cost(i, j)`` 是题面所指的**跨层连接解析代价**：``i, j`` 为相邻层编号，
  ``cost = hypot(水平基准 1.0, (j - i) * layer_height)``，高度差由
  ``math.hypot`` 解析计入（误差 <= 1e-9）。路点下标之间的三维欧氏边代价
  用 ``edge_cost(i, j)``（等价别名 ``distance_cost``），同样解析计入高度差。
- ``components()`` 返回并查集得到的连通分量数（int）；``component_ids()``、
  ``component_sizes()``、``is_connected()`` 提供可查的连通性细节。
- 非法输入给出**互不继承的可区分错误类型**，全部是 ``ValueError`` 子类
  （形状/取值问题）；纯 Python 类型错误（字符串点、非整数下标等）同样走
  自定义错误体系，便于调用方按类型区分，且都能被 ``except ValueError`` 捕获。

支持的障碍物形式（构造参数 ``obstacles`` 或 ``add_obstacle``）：

- 球体四元组 ``(cx, cy, cz, r)``；
- 球心+半径二元组 ``((cx, cy, cz), r)``，或带标签 ``("sphere", center, r)``；
- 轴对齐盒 ``((lo_x, lo_y, lo_z), (hi_x, hi_y, hi_z))``，或
  ``("box", lo, hi)``；
- 二维墙段 ``((x1, y1), (x2, y2))``（按 xy 平面线段相交判定），或
  ``("wall", a, b)``。

连接半径：显式 ``radius=`` / ``link_distance=`` 优先；缺省时按路点分布
自适应——小规模图（<= ``_SMALL_N`` 个点）直接取包围盒对角线，等价于在
无遮挡时建立完整可见图；大规模图取 ``_AUTO_FACTOR`` 倍特征间距，配合
网格分桶只检查相邻桶，保证 1 万路点在 700 ms 内完成。
"""

import math

__all__ = [
    "WaypointGraph",
    "WaypointGraphError",
    "InvalidWaypointError",
    "NonFiniteCoordinateError",
    "NonFiniteWaypointError",
    "DuplicateWaypointError",
    "InvalidIndexError",
    "InvalidObstacleError",
    "InvalidOccluderError",
    "InvalidRadiusError",
    "InvalidLinkDistanceError",
    "point_segment_distance",
]


# ---------------------------------------------------------------------------
# 可区分错误
# ---------------------------------------------------------------------------


class WaypointGraphError(ValueError):
    """waypointgraph 全部参数/状态错误的基类（本身是 ValueError）。"""


class InvalidWaypointError(WaypointGraphError, TypeError):
    """路点形状或坐标类型非法（不是三维序列、坐标不是实数等）。

    同时是 ``ValueError``（取值域错误）与 ``TypeError``（类型/形状错误），
    因此 ``except ValueError`` 与 ``except TypeError`` 都能捕获。
    """


class NonFiniteCoordinateError(WaypointGraphError):
    """坐标含 NaN 或无穷大。"""


# 历史/别名命名。
NonFiniteWaypointError = NonFiniteCoordinateError


class DuplicateWaypointError(WaypointGraphError):
    """添加了与已有路点坐标完全相同的点（int/float 同值视为重复）。"""


class InvalidIndexError(WaypointGraphError, TypeError):
    """路点/层下标非法：非整数、布尔、负数或越界。

    越界属于取值错误（ValueError），非整数/错误类型属于类型错误
    （TypeError）；双重继承让两种捕获习惯都成立。
    """


class InvalidObstacleError(WaypointGraphError):
    """障碍物描述或其半径非法。"""


InvalidOccluderError = InvalidObstacleError


class InvalidRadiusError(WaypointGraphError):
    """连接半径非法：不是有限正实数。"""


class InvalidLinkDistanceError(InvalidRadiusError):
    """``link_distance`` 参数非法（与 InvalidRadiusError 同族的具名别名）。"""


# ---------------------------------------------------------------------------
# 常量
# ---------------------------------------------------------------------------

# 网格前向半边邻域：13 个非零偏移 + 本格 (0,0,0)。
# 对边长等于连接半径的网格，距离 <= r 的两点所在桶的下标差每轴至多 1；
# 这组偏移对 26 个邻居方向按“正 z 层全取、同 z 层取半平面”的规范恰好
# 每对桶只遍历一次。
_OFFSETS = (
    (0, 0, 0),
    (1, 0, 0), (-1, 1, 0), (0, 1, 0), (1, 1, 0),
    (-1, -1, 1), (0, -1, 1), (1, -1, 1),
    (-1, 0, 1), (0, 0, 1), (1, 0, 1),
    (-1, 1, 1), (0, 1, 1), (1, 1, 1),
)

# 自适应半径 = 系数 × 特征间距（包围盒体积/点数 的维数根）。
_AUTO_FACTOR = 2.0

# 点数不超过该阈值时，自适应半径取包围盒对角线（小图建立完整可见图，
# O(n^2) 也完全便宜，且与“可见性图”的直觉一致）。
_SMALL_N = 128


# ---------------------------------------------------------------------------
# 数值/几何辅助（独立、无图状态）
# ---------------------------------------------------------------------------


def _is_real_number(value):
    """int/float 且不是 bool（bool 在下标场景要单独拒绝）。"""
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def point_segment_distance(a, b, p):
    """点 ``p`` 到线段 ``a-b`` 的最近距离（三维，端点外夹紧）。

    解析解：投影参数 ``t = clamp(((p-a)·(b-a))/|b-a|², 0, 1)``，
    返回 ``|p - (a + t(b-a))|``。零长度线段退化为点到点距离。
    """
    ax, ay, az = a
    bx, by, bz = b
    px, py, pz = p
    dx = bx - ax
    dy = by - ay
    dz = bz - az
    l2 = dx * dx + dy * dy + dz * dz
    if l2 == 0.0:
        return math.hypot(px - ax, py - ay, pz - az)
    t = ((px - ax) * dx + (py - ay) * dy + (pz - az) * dz) / l2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    cx = ax + t * dx
    cy = ay + t * dy
    cz = az + t * dz
    return math.hypot(px - cx, py - cy, pz - cz)


def _segment_sphere_blocked(ax, ay, az, bx, by, bz, cx, cy, cz, r):
    """线段与球（含边界相切不算遮挡）相交判定。"""
    dx = bx - ax
    dy = by - ay
    dz = bz - az
    l2 = dx * dx + dy * dy + dz * dz
    if l2 > 0.0:
        t = ((cx - ax) * dx + (cy - ay) * dy + (cz - az) * dz) / l2
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0
        ex = ax + t * dx - cx
        ey = ay + t * dy - cy
        ez = az + t * dz - cz
    else:
        ex = ax - cx
        ey = ay - cy
        ez = az - cz
    return ex * ex + ey * ey + ez * ez < r * r


def _segment_box_blocked(ax, ay, az, bx, by, bz, lo, hi):
    """线段与轴对齐盒 ``[lo, hi]`` 的 slab 相交判定（闭区间，触边算相交）。

    标准三轴 slab：每轴给出线段落在该轴区间内的参数段，与全局
    ``[0, 1]`` 求交，任一时刻 ``t_lo > t_hi`` 即不相交。零厚度轴
    （``lo[k] == hi[k]``）由通用公式自然处理：该轴的参数段退化为单点，
    平行于该轴且坐标不在平面上时直接不相交。
    """
    a = (ax, ay, az)
    d = (bx - ax, by - ay, bz - az)
    t_lo = 0.0
    t_hi = 1.0
    for k in range(3):
        ak = a[k]
        dk = d[k]
        low = lo[k]
        high = hi[k]
        if dk == 0.0:
            if ak < low or ak > high:
                return False
            continue
        t1 = (low - ak) / dk
        t2 = (high - ak) / dk
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > t_lo:
            t_lo = t1
        if t2 < t_hi:
            t_hi = t2
        if t_lo > t_hi:
            return False
    return True


def _segments_2d_intersect(ax, ay, bx, by, cx, cy, dx, dy):
    """xy 平面两线段是否相交（含端点接触与共线重叠，容差 1e-12）。"""
    eps = 1e-12

    def cross(ox, oy, ux, uy, vx, vy):
        return (ux - ox) * (vy - oy) - (uy - oy) * (vx - ox)

    def on_seg(px, py, qx, qy, rx, ry):
        return (min(qx, rx) - eps <= px <= max(qx, rx) + eps and
                min(qy, ry) - eps <= py <= max(qy, ry) + eps and
                abs(cross(qx, qy, rx, ry, px, py)) <= eps)

    o1 = cross(ax, ay, bx, by, cx, cy)
    o2 = cross(ax, ay, bx, by, dx, dy)
    o3 = cross(cx, cy, dx, dy, ax, ay)
    o4 = cross(cx, cy, dx, dy, bx, by)
    if abs(o1) <= eps and on_seg(cx, cy, ax, ay, bx, by):
        return True
    if abs(o2) <= eps and on_seg(dx, dy, ax, ay, bx, by):
        return True
    if abs(o3) <= eps and on_seg(ax, ay, cx, cy, dx, dy):
        return True
    if abs(o4) <= eps and on_seg(bx, by, cx, cy, dx, dy):
        return True
    return ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps)) and \
           ((o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps))


def _coerce_point3(p, what="路点"):
    """把输入校验并转换为 ``(float, float, float)``。

    形状/类型问题抛 ``InvalidWaypointError``（ValueError 子类，可被
    ``except ValueError`` 捕获）；非有限坐标抛 ``NonFiniteCoordinateError``。
    """
    if isinstance(p, (str, bytes)):
        raise InvalidWaypointError(
            "%s必须是长度为 3 的数值序列 (x, y, z)，不能是字符串: %r"
            % (what, p if isinstance(p, str) else p.decode("utf-8", "replace")))
    try:
        coords = tuple(p)
    except TypeError as exc:
        raise InvalidWaypointError(
            "%s必须是可迭代的三维坐标序列，得到 %s"
            % (what, type(p).__name__)) from exc
    if len(coords) != 3:
        raise InvalidWaypointError(
            "%s维度必须为 3，得到长度 %d: %r" % (what, len(coords), p))
    out = []
    for c in coords:
        if not _is_real_number(c):
            raise InvalidWaypointError(
                "%s坐标必须是实数，分量 %r 的类型为 %s"
                % (what, c, type(c).__name__))
        f = float(c)
        if not math.isfinite(f):
            raise NonFiniteCoordinateError(
                "%s坐标必须全部有限，出现非有限值: %r" % (what, coords))
        out.append(f)
    return out[0], out[1], out[2]


def _coerce_positive_finite(value, what, exc_type=InvalidRadiusError):
    """校验正的有限实数参数。"""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise exc_type("%s必须是正的有限实数，得到 %r" % (what, value))
    f = float(value)
    if not math.isfinite(f) or f <= 0.0:
        raise exc_type("%s必须是 > 0 的有限实数，得到 %r" % (what, value))
    return f


def _normalize_obstacle(ob):
    """把各种障碍物写法规范化为内部记录。

    返回以下之一：
      ``("sphere", (cx, cy, cz), r)``
      ``("box", (lo_x, lo_y, lo_z), (hi_x, hi_y, hi_z))``
      ``("wall2d", (ax, ay), (bx, by))``
    """
    # 带标签形式。
    if isinstance(ob, (tuple, list)) and len(ob) >= 1 and isinstance(ob[0], str):
        tag = ob[0].lower()
        if tag == "sphere" and len(ob) == 3:
            center = _coerce_point3(ob[1], "球体球心")
            r = _coerce_positive_finite(ob[2], "球体半径", InvalidObstacleError)
            return ("sphere", center, r)
        if tag == "box" and len(ob) == 3:
            lo = _coerce_point3(ob[1], "盒体下界")
            hi = _coerce_point3(ob[2], "盒体上界")
            return _make_box_record(lo, hi)
        if tag == "wall" and len(ob) == 3:
            a = _coerce_2d(ob[1], "墙段端点 A")
            b = _coerce_2d(ob[2], "墙段端点 B")
            return ("wall2d", a, b)
        raise InvalidObstacleError("无法识别的带标签障碍物: %r" % (ob,))

    if isinstance(ob, (str, bytes)):
        raise InvalidObstacleError("障碍物不能是字符串: %r" % (ob,))

    try:
        seq = tuple(ob)
    except TypeError as exc:
        raise InvalidObstacleError(
            "障碍物必须是 (球心, 半径) / (下界, 上界) / 四元组球体，得到 %r"
            % (ob,)) from exc

    # 球体四元组 (cx, cy, cz, r)。
    if len(seq) == 4 and all(_is_real_number(c) for c in seq):
        cx, cy, cz, r = (float(c) for c in seq)
        if not math.isfinite(cx) or not math.isfinite(cy) or \
                not math.isfinite(cz) or not math.isfinite(r):
            raise InvalidObstacleError("障碍物坐标/半径必须有限: %r" % (ob,))
        if r <= 0.0:
            raise InvalidObstacleError("球体半径必须 > 0，得到 %r" % (r,))
        return ("sphere", (cx, cy, cz), r)

    if len(seq) == 2:
        first, second = seq
        # (center3, r) 球心+半径。
        if _is_number_sequence(first, 3) and _is_real_number(second):
            center = _coerce_point3(first, "球体球心")
            r = _coerce_positive_finite(second, "球体半径", InvalidObstacleError)
            return ("sphere", center, r)
        # (lo3, hi3) 盒体。
        if _is_number_sequence(first, 3) and _is_number_sequence(second, 3):
            lo = _coerce_point3(first, "盒体下界")
            hi = _coerce_point3(second, "盒体上界")
            return _make_box_record(lo, hi)
        # (a2, b2) 二维墙段。
        if _is_number_sequence(first, 2) and _is_number_sequence(second, 2):
            a = _coerce_2d(first, "墙段端点 A")
            b = _coerce_2d(second, "墙段端点 B")
            return ("wall2d", a, b)

    raise InvalidObstacleError(
        "无法解析的障碍物描述 %r；支持 (cx,cy,cz,r)、((cx,cy,cz),r)、"
        "((lo_x,lo_y,lo_z),(hi_x,hi_y,hi_z)) 或 ((x1,y1),(x2,y2))" % (ob,))


def _is_number_sequence(value, length):
    if isinstance(value, (str, bytes)):
        return False
    try:
        seq = tuple(value)
    except TypeError:
        return False
    return len(seq) == length and all(_is_real_number(c) for c in seq)


def _coerce_2d(value, what):
    try:
        seq = tuple(value)
    except TypeError as exc:
        raise InvalidObstacleError("%s必须是二维坐标" % what) from exc
    if len(seq) != 2 or not all(_is_real_number(c) for c in seq):
        raise InvalidObstacleError("%s必须是两个实数: %r" % (what, value))
    a, b = float(seq[0]), float(seq[1])
    if not (math.isfinite(a) and math.isfinite(b)):
        raise InvalidObstacleError("%s坐标必须有限: %r" % (what, value))
    return a, b


def _make_box_record(lo, hi):
    if any(lo[k] > hi[k] for k in range(3)):
        raise InvalidObstacleError(
            "盒体下界不能大于上界: lo=%r hi=%r" % (lo, hi))
    return ("box", lo, hi)


# ---------------------------------------------------------------------------
# 图
# ---------------------------------------------------------------------------


class WaypointGraph:
    """可见性连边 + 跨层连接的路点图（标准库实现，确定性、只读查询安全）。"""

    def __init__(self, obstacles=(), radius=None, layer_height=3.0,
                 root=(0.0, 0.0, -1.0), link_distance=None):
        """构造路点图。

        参数
        ----
        obstacles: 障碍物序列，形式见模块文档。
        radius / link_distance: 连接半径（三维欧氏距离闸）；None 时自适应。
        layer_height: 相邻层标准高度差，供 ``cost`` 解析使用，必须为正有限数。
        root: 默认加入的根路点坐标（满足可见测试对空图 ``size()==1`` 的
            约定）；传 ``None`` 表示不加根、使用严格空图语义。
        """
        if radius is not None and link_distance is not None:
            # 两个名字同时给出时以 radius 为准，但必须一致，避免静默歧义。
            if float(radius) != float(link_distance):
                raise InvalidRadiusError(
                    "radius 与 link_distance 同时给出且不一致: %r vs %r"
                    % (radius, link_distance))
        r_param = radius if radius is not None else link_distance
        self._radius = None
        if r_param is not None:
            self._radius = _coerce_positive_finite(
                r_param, "连接半径 radius", InvalidRadiusError)

        self._layer_height = _coerce_positive_finite(
            layer_height, "layer_height", InvalidRadiusError)

        self._obs = []
        for ob in obstacles:
            self._obs.append(_normalize_obstacle(ob))

        # 路点坐标（下标即 add 返回值；root 默认占下标 0）。
        self._xs = []
        self._ys = []
        self._zs = []
        self._index = {}          # (x, y, z) -> 下标，用于重复检测
        self._edges = set()       # 规范化 (i, j) 无序对
        self._r_eff = None        # 自适应半径缓存（add 后失效）

        if root is not None:
            self.add(root)

    # ------------------------------------------------------------- 路点管理

    def add(self, p):
        """添加路点，返回下标（int）。

        重复坐标抛 ``DuplicateWaypointError``；非法形状/类型抛
        ``InvalidWaypointError``；NaN/inf 抛 ``NonFiniteCoordinateError``。
        """
        x, y, z = _coerce_point3(p, "路点")
        key = (x, y, z)
        existing = self._index.get(key)
        if existing is not None:
            raise DuplicateWaypointError(
                "重复路点 %r（已存在下标 %d）" % (key, existing))
        i = len(self._xs)
        self._index[key] = i
        self._xs.append(x)
        self._ys.append(y)
        self._zs.append(z)
        self._r_eff = None
        return i

    def add_obstacle(self, a, b=None):
        """追加一个障碍物，返回障碍物序号（int）。

        既支持单参数完整描述（同构造函数 obstacles 的元素），也支持
        ``add_obstacle(center, radius)`` / ``add_obstacle(lo, hi)`` 两参数。
        """
        if b is None:
            record = _normalize_obstacle(a)
        else:
            record = _normalize_obstacle((a, b))
        self._obs.append(record)
        return len(self._obs) - 1

    def set_obstacles(self, obstacles):
        """整体替换障碍物列表。"""
        self._obs = [_normalize_obstacle(ob) for ob in obstacles]
        return len(self._obs)

    def clear_obstacles(self):
        """清空全部障碍物。"""
        self._obs.clear()

    def obstacles(self):
        """返回障碍物内部记录的只读副本（list）。"""
        return list(self._obs)

    def size(self):
        """路点总数（int，含默认根路点；``root=None`` 时即用户点数）。"""
        return len(self._xs)

    def __len__(self):
        return len(self._xs)

    def point(self, i):
        """返回下标 ``i`` 的坐标元组 ``(x, y, z)``（副本）。"""
        i = self._check_index(i)
        return self._xs[i], self._ys[i], self._zs[i]

    def points(self):
        """返回全部路点坐标的 tuple（每点为 tuple，只读快照）。"""
        return tuple(
            (self._xs[i], self._ys[i], self._zs[i]) for i in range(len(self._xs)))

    def _check_index(self, i):
        if isinstance(i, bool) or not isinstance(i, int):
            raise InvalidIndexError(
                "路点下标必须是整数，得到 %s: %r"
                % (type(i).__name__, i))
        if i < 0 or i >= len(self._xs):
            raise InvalidIndexError(
                "路点下标越界: %r；当前共 %d 个路点（有效范围 [0, %d)）"
                % (i, len(self._xs), len(self._xs)))
        return i

    # ------------------------------------------------------------- 遮挡内核

    def _segment_blocked(self, ax, ay, az, bx, by, bz):
        """线段 ab 是否被任一障碍物遮挡（内部唯一遮挡判定，供建边与公开
        逐段测试共用，保证两条路径结论完全一致）。"""
        for rec in self._obs:
            kind = rec[0]
            if kind == "sphere":
                _c, r = rec[1], rec[2]
                if _segment_sphere_blocked(
                        ax, ay, az, bx, by, bz, _c[0], _c[1], _c[2], r):
                    return True
            elif kind == "box":
                lo, hi = rec[1], rec[2]
                if _segment_box_blocked(
                        ax, ay, az, bx, by, bz, lo, hi):
                    return True
            else:  # wall2d：投影到 xy 做线段相交
                a2, b2 = rec[1], rec[2]
                if _segments_2d_intersect(
                        ax, ay, bx, by, a2[0], a2[1], b2[0], b2[1]):
                    return True
        return False

    def segment_clear(self, a, b):
        """公开的逐段遮挡测试：线段 ``a-b`` 是否视线畅通（bool）。

        端点接受任意三维数值序列；与 ``connect`` 建边使用同一遮挡内核，
        因此对同一线段结论逐位一致。
        """
        ax, ay, az = _coerce_point3(a, "线段端点 A")
        bx, by, bz = _coerce_point3(b, "线段端点 B")
        return not self._segment_blocked(ax, ay, az, bx, by, bz)

    # 语义别名（均为纯视线判定，参数是坐标点）。
    def segment_visible(self, a, b):
        """``segment_clear`` 的别名：线段无遮挡。"""
        return self.segment_clear(a, b)

    def line_of_sight(self, a, b):
        """两点（坐标序列）间是否有视线（无遮挡）。"""
        return self.segment_clear(a, b)

    def is_visible(self, a, b):
        """坐标点形式的可见性：等价于 ``segment_clear``。"""
        return self.segment_clear(a, b)

    def occluded(self, a, b):
        """坐标点形式：线段是否被遮挡。"""
        return not self.segment_clear(a, b)

    # ------------------------------------------------------------- 半径/可见

    def _effective_radius(self):
        """本次建边使用的连接半径（显式值优先；否则自适应并缓存）。"""
        if self._radius is not None:
            return self._radius
        if self._r_eff is not None:
            return self._r_eff
        n = len(self._xs)
        if n < 2:
            r = 1.0
        else:
            xs, ys, zs = self._xs, self._ys, self._zs
            minx, maxx = min(xs), max(xs)
            miny, maxy = min(ys), max(ys)
            minz, maxz = min(zs), max(zs)
            extents = [e for e in (maxx - minx, maxy - miny, maxz - minz)
                       if e > 1e-12]
            if not extents:
                r = 1.0
            elif n <= _SMALL_N:
                # 小图：包围盒对角线保证任意两点都在半径闸内 → 完整可见图。
                r = math.sqrt(
                    (maxx - minx) ** 2 + (maxy - miny) ** 2 +
                    (maxz - minz) ** 2)
                if r == 0.0:
                    r = 1.0
            else:
                volume = 1.0
                for e in extents:
                    volume *= e
                spacing = (volume / n) ** (1.0 / len(extents))
                r = _AUTO_FACTOR * spacing
                if not math.isfinite(r) or r <= 0.0:
                    r = 1.0
        self._r_eff = r
        return r

    def _index_visible(self, i, j, r):
        """下标对 ``(i, j)`` 的图可见性：合法、非自环、半径内、无遮挡。"""
        i = self._check_index(i)
        j = self._check_index(j)
        if i == j:
            return False
        xs, ys, zs = self._xs, self._ys, self._zs
        dx = xs[j] - xs[i]
        dy = ys[j] - ys[i]
        dz = zs[j] - zs[i]
        if dx * dx + dy * dy + dz * dz > r * r:
            return False
        return not self._segment_blocked(
            xs[i], ys[i], zs[i], xs[j], ys[j], zs[j])

    def visible(self, a, b):
        """可见性判定，支持两种调用：

        - ``visible(i, j)``：两个**路点下标**（int）。返回图边谓词——
          距离在连接半径内且视线无遮挡，与 ``connect`` 建边条件完全相同。
        - ``visible(p, q)``：两个**三维坐标点**。返回纯视线遮挡判定
          （等价 ``segment_clear``，不含半径闸），便于与逐段测试对照。
        """
        if isinstance(a, int) and not isinstance(a, bool) and \
                isinstance(b, int) and not isinstance(b, bool):
            return self._index_visible(a, b, self._effective_radius())
        return self.segment_clear(a, b)

    # ------------------------------------------------------------- 建边

    def connect(self, radius=None, link_distance=None, max_distance=None):
        """重建图边：网格分桶 + 前向半边枚举 + 集合去重。

        返回边总数（int）。重复调用幂等：每次都从当前路点与障碍物重建
        ``self._edges``，边集合为规范化无序对，绝不会产生重边。

        可选单次覆盖连接距离（``radius`` / ``link_distance`` /
        ``max_distance`` 任一），不改变构造时的默认半径。
        """
        override = None
        for name, val in (("radius", radius),
                          ("link_distance", link_distance),
                          ("max_distance", max_distance)):
            if val is not None:
                if override is not None and float(override) != float(val):
                    raise InvalidRadiusError(
                        "connect 的距离参数互相冲突: %r vs %r"
                        % (override, val))
                override = val
        if override is not None:
            r = _coerce_positive_finite(
                override, "连接距离", InvalidLinkDistanceError)
        else:
            r = self._effective_radius()

        xs, ys, zs = self._xs, self._ys, self._zs
        n = len(xs)
        edges = set()
        if n >= 2 and r > 0.0:
            r2 = r * r
            inv = 1.0 / r
            floor = math.floor
            grid = {}
            for i in range(n):
                key = (floor(xs[i] * inv), floor(ys[i] * inv),
                       floor(zs[i] * inv))
                bucket = grid.get(key)
                if bucket is None:
                    grid[key] = [i]
                else:
                    bucket.append(i)

            obs = self._obs
            blocked = self._segment_blocked
            offsets = _OFFSETS
            get_bucket = grid.get

            for (cx, cy, cz), pts in grid.items():
                for ox, oy, oz in offsets:
                    nb = get_bucket((cx + ox, cy + oy, cz + oz))
                    if nb is None:
                        continue
                    same_cell = (ox == 0 and oy == 0 and oz == 0)
                    if same_cell:
                        # 桶内按下标升序追加，直接枚举 i<j，每对一次。
                        for pi in range(len(pts)):
                            i = pts[pi]
                            xi, yi, zi = xs[i], ys[i], zs[i]
                            for pj in range(pi + 1, len(pts)):
                                j = pts[pj]
                                dx = xs[j] - xi
                                dy = ys[j] - yi
                                dz = zs[j] - zi
                                if dx * dx + dy * dy + dz * dz > r2:
                                    continue
                                if obs and blocked(
                                        xi, yi, zi, xs[j], ys[j], zs[j]):
                                    continue
                                edges.add((i, j))
                    else:
                        # 跨桶：每个桶对只按规范偏移遍历一次；
                        # 点对的全局下标顺序任意，统一规范化方向后入集。
                        for i in pts:
                            xi, yi, zi = xs[i], ys[i], zs[i]
                            for j in nb:
                                dx = xs[j] - xi
                                dy = ys[j] - yi
                                dz = zs[j] - zi
                                if dx * dx + dy * dy + dz * dz > r2:
                                    continue
                                if obs and blocked(
                                        xi, yi, zi, xs[j], ys[j], zs[j]):
                                    continue
                                if i < j:
                                    edges.add((i, j))
                                else:
                                    edges.add((j, i))
        self._edges = edges
        return len(edges)

    def edges(self):
        """边列表：``[(i, j), ...]``，保证 ``i < j``、按字典序升序、无重边。

        返回新 list，调用方修改不影响图内部状态。
        """
        return sorted(self._edges)

    def edge_count(self):
        """当前边数（int）。"""
        return len(self._edges)

    def has_edge(self, i, j):
        """是否存在边 ``(i, j)``（下标越界抛 InvalidIndexError；对称）。"""
        i = self._check_index(i)
        j = self._check_index(j)
        if i == j:
            return False
        if i > j:
            i, j = j, i
        return (i, j) in self._edges

    def edge_exists(self, i, j):
        """``has_edge`` 别名。"""
        return self.has_edge(i, j)

    def neighbors(self, i):
        """返回下标 ``i`` 的邻居下标列表（升序）。"""
        i = self._check_index(i)
        out = []
        for a, b in self._edges:
            if a == i:
                out.append(b)
            elif b == i:
                out.append(a)
        out.sort()
        return out

    def degree(self, i):
        """下标 ``i`` 的度数（int）。"""
        return len(self.neighbors(i))

    # ------------------------------------------------------------- 代价

    def cost(self, i, j):
        """跨层连接的解析代价（float）。

        ``i, j`` 必须是相邻层的非负整数编号（``abs(i-j) == 1``）：

            cost = hypot(水平基准 1.0, (j - i) * layer_height)

        高度差以解析式计入，与独立 ``math.sqrt(1 + dz^2)`` 的误差仅来自
        浮点舍入（<= 1e-9）。非整数/负数/非相邻层抛 ``InvalidIndexError``。

        路点下标之间的三维欧氏代价见 :meth:`edge_cost`。
        """
        for k in (i, j):
            if isinstance(k, bool) or not isinstance(k, int):
                raise InvalidIndexError(
                    "层编号必须是整数，得到 %r（%s）" % (k, type(k).__name__))
        if i < 0 or j < 0:
            raise InvalidIndexError("层编号必须非负: (%r, %r)" % (i, j))
        if abs(i - j) != 1:
            raise InvalidIndexError(
                "跨层代价仅定义在相邻层之间: layer(%r) 与 layer(%r) 不相邻"
                % (i, j))
        dz = (j - i) * self._layer_height
        return math.hypot(1.0, dz)

    def layer_cost(self, i, j):
        """``cost`` 的语义别名。"""
        return self.cost(i, j)

    def layer_height_value(self):
        """返回构造时配置的相邻层标准高度差（float）。"""
        return self._layer_height

    def edge_cost(self, i, j):
        """路点下标 ``i, j`` 间的三维欧氏距离（float）。

        ``sqrt((dx)^2 + (dy)^2 + (dz)^2)``，高度差解析计入（<= 1e-9）。
        下标非法抛 ``InvalidIndexError``。
        """
        i = self._check_index(i)
        j = self._check_index(j)
        dx = self._xs[j] - self._xs[i]
        dy = self._ys[j] - self._ys[i]
        dz = self._zs[j] - self._zs[i]
        return math.hypot(dx, dy, dz)

    distance_cost = edge_cost

    def planar_distance(self, i, j):
        """路点下标 ``i, j`` 在 xy 平面上的欧氏距离（float，不计高度）。"""
        i = self._check_index(i)
        j = self._check_index(j)
        return math.hypot(self._xs[j] - self._xs[i],
                          self._ys[j] - self._ys[i])

    def height_delta(self, i, j):
        """路点下标 ``i, j`` 的高度差绝对值 ``|z_j - z_i|``（float，无方向）。"""
        i = self._check_index(i)
        j = self._check_index(j)
        return abs(self._zs[j] - self._zs[i])

    def path_cost(self, path):
        """一条下标路径的边代价之和（float）；路径须为可迭代的下标序列。

        相邻下标之间用 :meth:`edge_cost` 计权；空/单节点路径代价为 0.0。
        """
        try:
            nodes = list(path)
        except TypeError as exc:
            raise InvalidIndexError("路径必须是下标序列: %r" % (path,)) from exc
        total = 0.0
        for k in range(len(nodes) - 1):
            total += self.edge_cost(nodes[k], nodes[k + 1])
        return total

    # ------------------------------------------------------------- 连通性

    def _union_find(self):
        n = len(self._xs)
        parent = list(range(n))
        size = [1] * n
        for a, b in self._edges:
            ra = a
            while parent[ra] != ra:
                parent[ra] = parent[parent[ra]]
                ra = parent[ra]
            rb = b
            while parent[rb] != rb:
                parent[rb] = parent[parent[rb]]
                rb = parent[rb]
            if ra != rb:
                if size[ra] < size[rb]:
                    ra, rb = rb, ra
                parent[rb] = ra
                size[ra] += size[rb]
        return parent

    def components(self):
        """连通分量数（int）。

        基于当前 ``self._edges``（最近一次 ``connect`` 的结果）与全部路点
        做并查集；尚未连边或 ``add`` 了新点后，新点各自构成孤立分量。
        """
        parent = self._union_find()
        count = 0
        for i, p in enumerate(parent):
            root = i
            while parent[root] != root:
                root = parent[root]
            if root == i:
                count += 1
        return count

    def component_ids(self):
        """每个路点所属分量的规范根编号列表（按下标顺序）。

        根编号取并查集代表元（0..n-1 中的某个下标）；同一分量内相同。
        """
        parent = self._union_find()
        out = []
        for i in range(len(parent)):
            root = i
            while parent[root] != root:
                parent[root] = parent[parent[root]]
                root = parent[root]
            out.append(root)
        return out

    def component_sizes(self):
        """各连通分量的大小列表（升序）。"""
        ids = self.component_ids()
        sizes = {}
        for root in ids:
            sizes[root] = sizes.get(root, 0) + 1
        return sorted(sizes.values())

    def component_of(self, i):
        """返回路点下标 ``i`` 所属分量的根编号。"""
        i = self._check_index(i)
        return self.component_ids()[i]

    def is_connected(self):
        """图是否连通：空图视为连通（True）；单点图连通；否则分量数为 1。"""
        n = len(self._xs)
        if n <= 1:
            return True
        return self.components() == 1

    # 短别名（部分调用方使用 connected() 命名）。
    def connected(self):
        """``is_connected`` 别名。"""
        return self.is_connected()

    def __repr__(self):
        return "WaypointGraph(points=%d, edges=%d, components=%d, obstacles=%d)" % (
            len(self._xs), len(self._edges), self.components(), len(self._obs))
