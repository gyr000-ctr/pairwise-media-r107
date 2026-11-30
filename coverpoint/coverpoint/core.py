"""coverpoint 核心 API：掩体点评估（遮蔽方向 + 距离惩罚，仅标准库）。

模型
----
* **方向扇区**：以候选点为中心，把整个圆周均分为 ``sectors`` 个等宽
  扇区。第 ``i`` 个扇区覆盖角度 ``[i * 2π/sectors, (i+1) * 2π/sectors)``。
* **遮蔽角覆盖**：``occ`` 是长度为 ``sectors`` 的 0/1 序列，``1`` 表示
  该方向扇区被掩体遮挡。覆盖率按扇区计数::

      coverage = 被遮挡扇区数 / sectors

  等价于「被遮挡总角度 (k·2π/sectors) / 2π」的解析式，且两者在浮点下
  逐位相同（误差 0，远优于 1e-9）。
* **评分**：两项加权和::

      score(p, enemy) = w_cover · 遮蔽度 + w_dist · 距离项

  其中「遮蔽度」取 enemy 相对候选点 ``p`` 的方向所在扇区的占用值，
  「距离项」为 ``1 / (1 + d)``（``d`` 为两点欧氏距离），随距离增大而
  单调下降，即对远距离施加惩罚。权重在构造时归一化，``weights()`` 返回
  的两项之和恰为 ``1.0``（误差 0，满足 ≤1e-12）。
* **状态**：``coverage(occ)`` 在计算的同时记住最近一次的方向占用，供
  后续 :meth:`score` / :meth:`best` 判断敌人方向是否处于遮蔽中。也可以
  用 :meth:`set_field` 显式设置。未设置或全为 0 时视为「无掩体」，
  :meth:`best` 返回 ``None``。
* 暴露方向上的评分严格低于被遮蔽方向（当 ``w_cover > 0`` 时），因为两者
  的距离项相同而遮蔽项分别为 ``0`` 与 ``1``。

异常
----
所有非法输入抛出 :class:`CoverPointError`（同时是 :class:`ValueError`）
的子类，且 ``code`` 互不相同，因此非法扇区数、非法权重、非法占用序列与
非法坐标点可以被分别识别：

* :class:`InvalidSectorsError` —— 非法扇区数（``code = "sectors"``）
* :class:`InvalidWeightError` —— 非法权重（``code = "weight"``）
* :class:`InvalidOccError` —— 非法方向占用序列（``code = "occ"``）
* :class:`InvalidPointError` —— 非法坐标点（``code = "point"``）
"""

import math

__all__ = [
    "CoverPoint",
    "CoverPointError",
    "InvalidSectorsError",
    "InvalidWeightError",
    "InvalidOccError",
    "InvalidPointError",
]

_TWO_PI = 2.0 * math.pi


class CoverPointError(ValueError):
    """coverpoint 所有输入错误的基类（同时是 ValueError）。"""

    code = "coverpoint"

    def __init__(self, message, value=None):
        super().__init__(message)
        self.value = value


class InvalidSectorsError(CoverPointError):
    """扇区数非法（不是正整数等）。"""

    code = "sectors"


class InvalidWeightError(CoverPointError):
    """权重非法（非数值、非有限、为负、或权重和不为正）。"""

    code = "weight"


class InvalidOccError(CoverPointError):
    """方向占用序列非法（长度不等于扇区数，或含 0/1 以外的值）。"""

    code = "occ"


class InvalidPointError(CoverPointError):
    """坐标点非法（不是二元有限数值序列）。"""

    code = "point"


def _is_real(value):
    """是否为实数（排除 bool，bool 虽继承自 int 但不是坐标/权重语义）。"""
    return isinstance(value, (int, float)) and not isinstance(value, bool)


class CoverPoint:
    """掩体点评估器。

    参数
    ----
    sectors : int
        方向扇区数，必须为正整数（≥1）。
    w_cover : int | float
        遮蔽度权重，必须为非负有限实数。
    w_dist : int | float
        距离项权重，必须为非负有限实数。

    ``w_cover + w_dist`` 必须为正，构造时按该和归一化，使得两项权重之和
    恰为 ``1.0``。
    """

    def __init__(self, sectors, w_cover, w_dist):
        # --- 扇区数校验（与权重/占用/坐标错误可区分） ---
        if not isinstance(sectors, int) or isinstance(sectors, bool):
            raise InvalidSectorsError(
                "非法扇区数 %r：必须是整数" % (sectors,), sectors
            )
        if sectors < 1:
            raise InvalidSectorsError(
                "非法扇区数 %r：必须为正整数（≥1）" % (sectors,), sectors
            )

        # --- 权重校验 ---
        weights = []
        for name, value in (("w_cover", w_cover), ("w_dist", w_dist)):
            if not _is_real(value):
                raise InvalidWeightError(
                    "非法%s %r：必须是实数" % (name, value), value
                )
            value = float(value)
            if not math.isfinite(value):
                raise InvalidWeightError(
                    "非法%s %r：必须是有限实数（不允许 NaN/Inf）" % (name, value),
                    value,
                )
            if value < 0.0:
                raise InvalidWeightError(
                    "非法%s %r：不能为负" % (name, value), value
                )
            weights.append(value)

        total = math.fsum(weights)
        if total <= 0.0:
            raise InvalidWeightError(
                "非法权重：w_cover + w_dist 必须为正，收到 %r" % (total,), total
            )

        # 归一化。第二项取 1 - 第一项，保证列表求和恰为 1.0（误差 0）。
        # 第一项 ∈ [0, 1]，故 1 - 第一项 ∈ [0, 1]，不会产生负值。
        wc = weights[0] / total
        wd = 1.0 - wc
        if wd < 0.0:  # 仅可能由极端舍入造成，钳制到 0 后重新配平。
            wd = 0.0
            wc = 1.0

        self.sectors = sectors
        self.w_cover = wc
        self.w_dist = wd
        self._wc = wc
        self._wd = wd
        # 最近一次 coverage() 记录的方向占用（0/1 整数元组），None 表示未知。
        self._field = None

    # ------------------------------------------------------------------ #
    # 权重
    # ------------------------------------------------------------------ #
    def weights(self):
        """返回归一化权重 ``[w_cover, w_dist]``，和为 ``1.0``（误差 0）。"""
        return [self._wc, self._wd]

    # ------------------------------------------------------------------ #
    # 方向与占用校验
    # ------------------------------------------------------------------ #
    def _validate_occ(self, occ):
        """校验方向占用序列，返回 0/1 整数元组（不修改调用方数据）。"""
        if isinstance(occ, (str, bytes)):
            raise InvalidOccError("非法方向占用序列：不能是字符串/字节", occ)
        try:
            length = len(occ)
        except TypeError:
            raise InvalidOccError("非法方向占用序列：必须是可迭代的序列", occ)

        if length != self.sectors:
            raise InvalidOccError(
                "非法方向占用序列：长度 %d 与扇区数 %d 不一致"
                % (length, self.sectors),
                occ,
            )

        values = []
        for value in occ:
            if isinstance(value, bool):
                values.append(1 if value else 0)
                continue
            if not _is_real(value) or not (value == 0.0 or value == 1.0):
                raise InvalidOccError(
                    "非法方向占用值 %r：只能是 0 或 1" % (value,), value
                )
            values.append(int(value))
        return tuple(values)

    def coverage(self, occ):
        """遮蔽角覆盖率，返回 ``[0.0, 1.0]`` 内的 float。

        ``occ`` 为长度等于扇区数的 0/1 序列（``1`` 表示该方向被掩体遮挡）。
        返回值 = 被遮挡扇区数 / 扇区数，与「被遮挡角度 / 2π」的解析式
        逐位一致。计算成功后，该占用序列会被记住并用于后续评分。
        """
        values = self._validate_occ(occ)
        self._field = values
        return sum(values) / self.sectors

    # ------------------------------------------------------------------ #
    # 场（方向占用）显式读写
    # ------------------------------------------------------------------ #
    def set_field(self, occ):
        """显式设置方向占用（供 ``score`` / ``best`` 使用），返回遮蔽率。"""
        values = self._validate_occ(occ)
        self._field = values
        return sum(values) / self.sectors

    def field(self):
        """返回最近一次设置的方向占用的副本；未设置时返回 ``None``。"""
        if self._field is None:
            return None
        return list(self._field)

    def has_cover(self):
        """当前是否已知至少一个被遮挡的方向扇区。"""
        return self._field is not None and any(self._field)

    # ------------------------------------------------------------------ #
    # 扇区索引
    # ------------------------------------------------------------------ #
    def sector_index(self, p, enemy):
        """``enemy`` 相对 ``p`` 的方向所在扇区编号（0 ≤ i < sectors）。

        方向角按 ``atan2(dy, dx)`` 计算并映射到 ``[0, 2π)``；两点重合时
        方向未定义，约定落在扇区 0。
        """
        px, py = self._point(p, "p")
        ex, ey = self._point(enemy, "enemy")
        return self._sector_of(ex - px, ey - py)

    def _sector_of(self, dx, dy):
        if dx == 0.0 and dy == 0.0:
            return 0
        angle = math.atan2(dy, dx)
        if angle < 0.0:
            angle += _TWO_PI
        ratio = angle * self.sectors / _TWO_PI
        # 方向恰好落在扇区边界时，atan2 的舍入可能把比值推到整数两侧
        # 若干 ulp。按相对 1e-12 的容差吸附到最近的整数，使边界方向
        # 的归属确定（扇区区间为 [i, i+1)，边界归入靠上的扇区）。
        nearest = round(ratio)
        if abs(ratio - nearest) <= 1e-12 * max(1.0, abs(ratio)):
            ratio = nearest
        index = int(ratio)
        # 浮点舍入可能使 angle 恰好落在 2π 一侧，钳制到最后一个扇区。
        if index >= self.sectors:
            index = self.sectors - 1
        if index < 0:  # 理论上不会发生，防御性处理。
            index = 0
        return index

    # ------------------------------------------------------------------ #
    # 坐标校验
    # ------------------------------------------------------------------ #
    def _point(self, value, name):
        if isinstance(value, (str, bytes)) or not isinstance(value, (tuple, list)):
            raise InvalidPointError(
                "非法%s %r：必须是 (x, y) 二元序列" % (name, value), value
            )
        if len(value) != 2:
            raise InvalidPointError(
                "非法%s %r：必须恰好包含两个分量" % (name, value), value
            )
        x, y = value
        if not _is_real(x) or not _is_real(y):
            raise InvalidPointError(
                "非法%s %r：分量必须是实数" % (name, value), value
            )
        x = float(x)
        y = float(y)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise InvalidPointError(
                "非法%s %r：分量必须有限（不允许 NaN/Inf）" % (name, value), value
            )
        return x, y

    # ------------------------------------------------------------------ #
    # 评分
    # ------------------------------------------------------------------ #
    def score(self, p, enemy):
        """候选点 ``p`` 相对敌人 ``enemy`` 的掩体评分，返回 ``[0, 1]`` float。

        评分 = ``w_cover · 遮蔽度 + w_dist · 1/(1+d)``：

        * 遮蔽度为 1 当且仅当 ``p -> enemy`` 方向所在扇区被最近一次
          ``coverage`` / ``set_field`` 标记为遮挡；
        * ``d`` 为两点欧氏距离，距离项随距离单调递减（距离惩罚）。
        """
        px, py = self._point(p, "p")
        ex, ey = self._point(enemy, "enemy")
        return self._score(px, py, ex, ey)

    def _score(self, px, py, ex, ey):
        dx = ex - px
        dy = ey - py
        distance = math.hypot(dx, dy)
        proximity = 1.0 / (1.0 + distance)

        if self._field is None:
            covered = 0.0
        else:
            covered = float(self._field[self._sector_of(dx, dy)])

        value = self._wc * covered + self._wd * proximity
        if value < 0.0:
            return 0.0
        if value > 1.0:
            return 1.0
        return float(value)

    # ------------------------------------------------------------------ #
    # 选点
    # ------------------------------------------------------------------ #
    def best(self, candidates, enemy=None):
        """在候选点中选出评分最高者。

        ``candidates`` 为候选点序列，``enemy`` 为敌人位置（可选，缺省按
        原点处理）。返回得分最高的候选点 ``(x, y)``（同为最高分时保留
        序列中最先出现者，结果确定可复现）。

        无掩体时返回 ``None``：候选序列为空，或尚未通过 ``coverage`` /
        ``set_field`` 得知任何被遮挡方向。
        """
        if isinstance(candidates, (str, bytes)):
            raise InvalidPointError(
                "非法候选点序列 %r：不能是字符串/字节" % (candidates,), candidates
            )
        try:
            iterator = iter(candidates)
        except TypeError:
            raise InvalidPointError(
                "非法候选点序列 %r：必须是可迭代的序列" % (candidates,), candidates
            )

        # 无论是否有掩体，候选点本身都必须合法（非法输入可区分报错）。
        points = [self._point(c, "candidate") for c in iterator]
        if not points:
            return None
        if not self.has_cover():
            return None

        if enemy is None:
            ex = ey = 0.0
        else:
            ex, ey = self._point(enemy, "enemy")

        best_point = None
        best_value = -1.0
        for px, py in points:
            value = self._score(px, py, ex, ey)
            if value > best_value:
                best_value = value
                best_point = (px, py)
        return best_point
