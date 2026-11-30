"""aggroshare 核心实现（仅标准库）。

数据模型
--------
每个目标（tank）用 ``(name, mitigation)`` 或 ``(name, mitigation, cap)`` 描述：

* ``name``      —— 可哈希的目标名（通常是字符串）；
* ``mitigation``—— 减伤比例，取值 ``[0, 1]``，权重为 ``1 - mitigation``；
* ``cap``       —— 该目标可承受的仇恨上限；``None`` / ``inf`` 表示无上限。

权重按阶段 ``pull``（开怪）/ ``stable``（稳定）/ ``execute``（斩杀）区分。
``mitigation`` 可以是单个数字，也可以是 ``{阶段: 数值}`` 映射（同时接受
``开怪/稳定/斩杀`` 中文别名），从而实现分阶段权重。

分摊规则
--------
* 初始按权重分配 ``total * w_i``；
* 超过目标上限的部分按剩余目标的权重再次分配，迭代直至收敛（水位法）；
* 全部目标都到达上限仍有剩余时，剩余量作为「缺口」记录；
* 权重为 0（减伤 100%）的目标恒分摊 0；
* 浮点路径各目标之和等于总仇恨（误差 ≤ 1e-12，实际为舍入误差）；
* 整数路径使用最大余数法，逐目标与浮点路径相差 ≤ 1。

错误类型
--------
非法阶段名抛 :class:`InvalidStageError`，非法上限抛 :class:`InvalidCapError`，
二者均为 :class:`ValueError` 的子类但互不继承，可区分捕获。
"""

import math
from collections.abc import Mapping

__all__ = [
    "AggroShare",
    "AggroShareError",
    "InvalidTotalError",
    "InvalidTankError",
    "InvalidRatioError",
    "InvalidStageError",
    "InvalidCapError",
    "STAGES",
]

#: 规范阶段名（顺序固定）。
STAGES = ("pull", "stable", "execute")

_STAGE_ALIASES = {
    "pull": "pull",
    "stable": "stable",
    "execute": "execute",
    "开怪": "pull",
    "稳定": "stable",
    "斩杀": "execute",
}
_STAGE_ZH = {"pull": "开怪", "stable": "稳定", "execute": "斩杀"}

# 认为「数值相等」的绝对容差；用于缺口判定。
_TOL = 1e-12

_INF = math.inf


class AggroShareError(ValueError):
    """aggroshare 所有非法输入的基类。"""


class InvalidTotalError(AggroShareError):
    """总仇恨非法（非数值、非有限或 ≤ 0）。"""


class InvalidTankError(AggroShareError):
    """目标列表非法（为空、结构错误、名字重复/不可哈希）。"""


class InvalidRatioError(AggroShareError):
    """减伤比例非法（非数值、NaN/∞ 或不在 [0, 1] 内）。"""


class InvalidStageError(AggroShareError):
    """非法阶段名。"""


class InvalidCapError(AggroShareError):
    """非法上限（非数值、NaN 或 < 0）。"""


# ---------------------------------------------------------------------------
# 校验辅助
# ---------------------------------------------------------------------------


def _is_real(value):
    # bool 是 int 的子类，但把 True/False 当数值使用没有意义。
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _check_total(total):
    if not _is_real(total):
        raise InvalidTotalError("总仇恨必须是数值: %r" % (total,))
    value = float(total)
    if not math.isfinite(value) or value <= 0.0:
        raise InvalidTotalError("总仇恨必须是有限正数: %r" % (total,))
    return value


def _check_ratio(ratio):
    if not _is_real(ratio):
        raise InvalidRatioError("减伤比例必须是数值: %r" % (ratio,))
    value = float(ratio)
    if not math.isfinite(value):
        raise InvalidRatioError("减伤比例必须是有限数: %r" % (ratio,))
    if value < 0.0 or value > 1.0:
        raise InvalidRatioError("减伤比例必须在 [0, 1] 内: %r" % (ratio,))
    return value


def _check_cap(cap):
    if cap is None:
        return _INF
    if not _is_real(cap):
        raise InvalidCapError("仇恨上限必须是数值或 None: %r" % (cap,))
    value = float(cap)
    if math.isnan(value) or value < 0.0:
        raise InvalidCapError("仇恨上限必须是有限非负数（或 inf）: %r" % (cap,))
    return value


def _check_stage(stage):
    if not isinstance(stage, str):
        raise InvalidStageError("阶段名必须是字符串: %r" % (stage,))
    try:
        return _STAGE_ALIASES[stage]
    except KeyError:
        raise InvalidStageError(
            "非法阶段名 %r，可选值: %s" % (stage, ", ".join(STAGES))
        ) from None


def _stage_ratio(ratio, stage):
    """从 ``{阶段: 比例}`` 映射中取出当前阶段的比例。"""
    if stage in ratio:
        return ratio[stage]
    zh = _STAGE_ZH.get(stage)
    if zh is not None and zh in ratio:
        return ratio[zh]
    raise InvalidRatioError("减伤比例缺少阶段 %r 的取值: %r" % (stage, ratio))


def _name_key(name):
    # 与输入顺序无关的稳定排序键，保证分摊结果逐位一致。
    if type(name) is str:
        return (0, name)
    return (1, type(name).__name__, repr(name), id(name))


def _validate_ratio(ratio, stage):
    """比例校验快路径：float 占比最高，其次才是映射。"""
    kind = type(ratio)
    if kind is float:
        # NaN / ±inf 都不满足双重比较。
        if not (0.0 <= ratio <= 1.0):
            raise InvalidRatioError("减伤比例必须在 [0, 1] 内: %r" % (ratio,))
        return ratio
    if kind is int:
        return _check_ratio(ratio)
    if isinstance(ratio, Mapping):
        return _check_ratio(_stage_ratio(ratio, stage))
    return _check_ratio(ratio)


def _validate_cap(cap):
    kind = type(cap)
    if kind is float:
        if math.isnan(cap) or cap < 0.0:
            raise InvalidCapError("仇恨上限必须是有限非负数（或 inf）: %r" % (cap,))
        return cap
    return _check_cap(cap)


def _parse_item(item, stage):
    if type(item) is tuple or type(item) is list:
        size = len(item)
        if size < 2:
            raise InvalidTankError("目标必须是 (name, mitigation[, cap]): %r" % (item,))
        name = item[0]
        ratio = item[1]
        cap = item[2] if size > 2 else None
    elif isinstance(item, Mapping):
        if "name" in item:
            name = item["name"]
            ratio = item.get(
                "mitigation",
                item.get("ratio", item.get("reduction", item.get("weight"))),
            )
            cap = item.get("cap", item.get("limit", item.get("max")))
        elif len(item) == 1:
            name, value = next(iter(item.items()))
            if isinstance(value, Mapping):
                ratio = value.get(
                    "mitigation",
                    value.get("ratio", value.get("reduction", value.get("weight"))),
                )
                cap = value.get("cap", value.get("limit", value.get("max")))
            elif isinstance(value, (tuple, list)):
                if not value:
                    raise InvalidTankError("目标必须包含减伤比例: %r" % (item,))
                ratio = value[0]
                cap = value[1] if len(value) > 1 else None
            else:
                ratio = value
                cap = None
        else:
            raise InvalidTankError("无法解析的目标描述: %r" % (item,))
        if ratio is None:
            raise InvalidTankError("目标缺少减伤比例: %r" % (item,))
    else:
        if isinstance(item, (str, bytes, bytearray)):
            raise InvalidTankError("目标描述不能是字符串: %r" % (item,))
        try:
            size = len(item)
            name = item[0]
            ratio = item[1]
            cap = item[2] if size > 2 else None
        except (TypeError, IndexError, KeyError):
            raise InvalidTankError("无法解析的目标描述: %r" % (item,)) from None
        if size < 2:
            raise InvalidTankError("目标必须是 (name, mitigation[, cap]): %r" % (item,))

    return name, _validate_ratio(ratio, stage), _validate_cap(cap)


def _parse(tanks, stage):
    """把多种输入形式统一成 ``[(name, ratio, cap), ...]``。"""
    if tanks is None:
        raise InvalidTankError("目标列表不能为空")
    kind = type(tanks)
    if kind is list or kind is tuple:
        raw = tanks
    elif isinstance(tanks, Mapping):
        raw = list(tanks.items())
    else:
        if isinstance(tanks, (str, bytes, bytearray)):
            raise InvalidTankError("目标列表不能是字符串: %r" % (tanks,))
        try:
            raw = list(tanks)
        except TypeError:
            raise InvalidTankError("目标列表必须是可迭代对象: %r" % (tanks,)) from None
    if not raw:
        raise InvalidTankError("目标列表不能为空")

    entries = []
    seen = set()
    for item in raw:
        name, ratio, cap = _parse_item(item, stage)
        try:
            if name in seen:
                raise InvalidTankError("目标名重复: %r" % (name,))
        except TypeError:
            raise InvalidTankError("目标名不可哈希: %r" % (name,)) from None
        seen.add(name)
        entries.append((name, ratio, cap))
    return entries


def _weights(entries):
    effective = [1.0 - entry[1] for entry in entries]
    denom = math.fsum(effective)
    if denom <= 0.0:
        # 所有目标都减伤 100%：无人能持有仇恨。
        return [0.0] * len(effective)
    return [value / denom for value in effective]


def _resolve_caps(entries, caps):
    if caps is None:
        return [entry[2] for entry in entries]
    if isinstance(caps, Mapping):
        result = []
        for entry in entries:
            if entry[0] in caps:
                result.append(_validate_cap(caps[entry[0]]))
            else:
                result.append(entry[2])
        return result
    try:
        values = list(caps)
    except TypeError:
        raise InvalidCapError("上限必须是映射或序列: %r" % (caps,)) from None
    if len(values) != len(entries):
        raise InvalidCapError(
            "上限数量 %d 与目标数量 %d 不一致" % (len(values), len(entries))
        )
    return [_validate_cap(value) for value in values]


def _allocate(entries, weight, caps, total):
    """带上限的迭代二次分配（水位法），返回 ``(alloc, gap)``。

    目标顺序按名字的稳定键规范化，因此结果与输入顺序无关且逐位可复现。
    被置顶的目标精确落在上限上，绝不越过。
    """
    count = len(entries)
    alloc = [0.0] * count
    names = [entry[0] for entry in entries]
    try:
        order = sorted(range(count), key=names.__getitem__)
    except TypeError:
        order = sorted(range(count), key=lambda i: _name_key(names[i]))
    active = [i for i in order if weight[i] > 0.0 and caps[i] > 0.0]
    remaining = total

    while active and remaining > 0.0:
        weight_sum = math.fsum(weight[i] for i in active)
        if weight_sum <= 0.0:
            break
        capped = [
            i for i in active
            if remaining * weight[i] / weight_sum > caps[i] - alloc[i]
        ]
        if not capped:
            for i in active:
                alloc[i] = remaining * weight[i] / weight_sum
            remaining = 0.0
            break
        for i in capped:
            alloc[i] = caps[i]
        # 用 fsum 重算剩余量，使舍入与置顶目标的处理顺序无关。
        remaining = total - math.fsum(alloc)
        active = [i for i in active if alloc[i] < caps[i]]

    # 关闭浮点残差：把 total - Σalloc 的舍入误差补到尚有余量的目标上。
    # 优先选择既未触顶也未归零的目标，避免把精确落在上限上的值扰动成
    # 3 - 1e-14 之类的近似值。
    residual = total - math.fsum(alloc)
    if residual != 0.0:
        fallback = None
        chosen = None
        for i in reversed(order):
            if weight[i] <= 0.0:
                continue
            adjusted = alloc[i] + residual
            if not (0.0 <= adjusted <= caps[i]):
                continue
            if fallback is None:
                fallback = (i, adjusted)
            if 0.0 < alloc[i] < caps[i]:
                chosen = (i, adjusted)
                break
        if chosen is None:
            chosen = fallback
        if chosen is not None:
            alloc[chosen[0]] = chosen[1]
            residual = 0.0
    gap = residual if residual > _TOL * max(1.0, total) else 0.0
    return alloc, gap


class AggroShare:
    """仇恨分摊器。"""

    def __init__(self, total, stage="stable"):
        self._total = _check_total(total)
        self._stage = _check_stage(stage)
        self._gap = 0.0
        self._alloc = {}
        self._shared = 0.0

    # -- 基本属性 ---------------------------------------------------------

    @property
    def total(self):
        return self._total

    @property
    def stage(self):
        return self._stage

    @property
    def gap(self):
        """最近一次分摊无法分配出去的缺口（无缺口为 0.0）。"""
        return self._gap

    unallocated = gap

    @property
    def allocations(self):
        """已累计分摊量（由 :meth:`distribute` 维护）的副本。"""
        return dict(self._alloc)

    @property
    def shared(self):
        """已累计分摊的总量。"""
        return self._shared

    # -- 权重 -------------------------------------------------------------

    def weights(self, tanks, stage=None):
        """返回与 ``tanks`` 顺序一致的归一化权重列表（float）。

        权重之和为 1（全部减伤 100% 时全为 0）。不同阶段可使用不同的
        ``{阶段: 减伤}`` 数据，从而得到分阶段权重。
        """
        current = self._stage if stage is None else _check_stage(stage)
        return _weights(_parse(tanks, current))

    # -- 浮点分摊 ---------------------------------------------------------

    def share(self, tanks, caps=None, stage=None, integer=False):
        """把总仇恨按权重分摊到各目标，返回 ``{name: 分摊量}``。

        ``caps`` 可覆盖目标自带的上限（映射或与目标等长的序列）。
        无法完全分配时，返回的各目标均为其上限，缺口见 :attr:`gap`
        或 :meth:`share_with_gap`。
        """
        if integer:
            return self.share_int(tanks, caps=caps, stage=stage)

        current = self._stage if stage is None else _check_stage(stage)
        entries = _parse(tanks, current)
        weight = _weights(entries)
        cap_values = _resolve_caps(entries, caps)
        alloc, gap = _allocate(entries, weight, cap_values, self._total)
        self._gap = gap
        names = [entry[0] for entry in entries]
        return dict(zip(names, alloc))

    def share_with_gap(self, tanks, caps=None, stage=None, integer=False):
        """同 :meth:`share`，额外返回 ``(分摊结果, 缺口)``。"""
        result = self.share(tanks, caps=caps, stage=stage, integer=integer)
        return result, self._gap

    # -- 整数分摊 ---------------------------------------------------------

    def share_int(self, tanks, caps=None, stage=None):
        """整数分摊（最大余数法），返回 ``{name: int}``。

        整数总量取 ``floor(total)``；各目标与同参数浮点分摊的差 ≤ 1，
        且不超过其整数上限 ``floor(cap)``。
        """
        current = self._stage if stage is None else _check_stage(stage)
        entries = _parse(tanks, current)
        weight = _weights(entries)
        cap_values = _resolve_caps(entries, caps)

        # 以浮点路径为基准计算大余数，确保与浮点路径逐目标相差 ≤ 1。
        alloc, float_gap = _allocate(entries, weight, cap_values, self._total)
        # 无法全部分配时，整数总量也相应扣除缺口，保持两条路径一致。
        total_int = int(math.floor(self._total - float_gap))
        base = [int(value) for value in alloc]  # floor，因 alloc >= 0
        left = total_int - sum(base)

        count = len(entries)
        names = [entry[0] for entry in entries]
        left = total_int - sum(base)
        if left == 0:
            gap = 0.0
        elif left > 0:
            remaining = left
            cap_int = [
                _INF if math.isinf(cap) else int(cap) for cap in cap_values
            ]
            # 余数量化到 1e-9 再比较：浮点残差带来的 1e-14 级噪声不应
            # 改变并列目标的取整顺序，并列时一律按名字序决定。
            remainders = [round(alloc[i] - base[i], 9) for i in range(count)]
            try:
                ranked = sorted(
                    range(count),
                    key=lambda i: (-remainders[i], names[i]),
                )
            except TypeError:
                ranked = sorted(
                    range(count),
                    key=lambda i: (-remainders[i], _name_key(names[i])),
                )
            for i in ranked:
                if remaining <= 0:
                    break
                if weight[i] > 0.0 and base[i] < cap_int[i]:
                    base[i] += 1
                    remaining -= 1
            gap = float(remaining)
        else:
            # 理论上不会发生；保守地从余数最小的目标回收。
            remaining = -left
            ranked = sorted(
                range(count), key=lambda i: (alloc[i] - base[i], _name_key(names[i]))
            )
            for i in ranked:
                if remaining <= 0:
                    break
                if base[i] > 0:
                    base[i] -= 1
                    remaining -= 1
            gap = 0.0

        if float_gap > 0.0:
            gap = max(gap, float_gap)
        self._gap = gap
        return dict(zip(names, base))

    # -- 分阶段累计 -------------------------------------------------------

    def switch_stage(self, stage):
        """切换阶段。已分摊量原样保留（阶段切换守恒）。"""
        self._stage = _check_stage(stage)
        return self._stage

    set_stage = switch_stage

    def distribute(self, tanks, amount=None, caps=None):
        """按当前阶段权重继续分摊增量，并累计到已分摊量中。

        ``amount`` 默认取剩余未分摊的总量。阶段切换不会改动已分摊量。
        """
        entries = _parse(tanks, self._stage)
        weight = _weights(entries)
        cap_values = _resolve_caps(entries, caps)
        if amount is None:
            amount = self._total - self._shared
        else:
            if not _is_real(amount):
                raise InvalidTotalError("分摊量必须是数值: %r" % (amount,))
            amount = float(amount)
            if not math.isfinite(amount) or amount < 0.0:
                raise InvalidTotalError("分摊量必须是有限非负数: %r" % (amount,))
            # 总量是硬上限：累计分摊不会超过 total。
            amount = min(amount, self._total - self._shared)
        if amount <= 0.0:
            self._gap = 0.0
            return dict(self._alloc)

        # 上限按「累计后」计算：扣除该目标已分摊量。
        room = []
        for entry, cap in zip(entries, cap_values):
            left = _INF if math.isinf(cap) else cap - self._alloc.get(entry[0], 0.0)
            room.append(left if left > 0.0 else 0.0)
        alloc, gap = _allocate(entries, weight, room, amount)
        for entry, value in zip(entries, alloc):
            self._alloc[entry[0]] = self._alloc.get(entry[0], 0.0) + value
        self._shared += amount - gap
        self._gap = gap
        return dict(zip([entry[0] for entry in entries], alloc))

    def reset(self):
        """清空累计分摊状态（不清除总量与阶段）。"""
        self._alloc = {}
        self._shared = 0.0
        self._gap = 0.0
        return self
