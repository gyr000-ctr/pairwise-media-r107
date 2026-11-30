"""escortpath 核心 API（仅标准库）。

护航点：沿路径按弧长等距取点；
威胁规避：对落入威胁圆的采样点沿固定侧向平移出圆（带安全余量），
迭代过程中代价（相交段数, 路径长度）单调下降，且结果不与障碍相交、
护航偏移不超过 max_offset。
"""

import math

__all__ = ["EscortPath"]

# 规避迭代次数上限
_MAX_DODGE_ITERS = 12
# 重采样点数上限（性能保护：1 万点规模远低于 700 ms）
_MAX_SAMPLES = 200_000


def _as_point(p, what="point"):
    try:
        x, y = p
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{what} must be a 2D point, got {p!r}") from exc
    try:
        x = float(x)
        y = float(y)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{what} coordinates must be numbers, got {p!r}") from exc
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError(f"{what} coordinates must be finite, got {p!r}")
    return (x, y)


def _validate_path(path):
    if not isinstance(path, (list, tuple)) or len(path) == 0:
        raise ValueError("path must be a non-empty sequence of 2D points")
    return [_as_point(p, "path point") for p in path]


def _validate_threats(threats):
    if threats is None:
        return []
    if not isinstance(threats, (list, tuple)):
        raise ValueError("threats must be a sequence of (center, radius)")
    out = []
    for t in threats:
        try:
            center, radius = t
        except (TypeError, ValueError) as exc:
            raise ValueError(f"threat must be (center, radius), got {t!r}") from exc
        cx, cy = _as_point(center, "threat center")
        try:
            r = float(radius)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"threat radius must be a number, got {radius!r}") from exc
        if not math.isfinite(r) or r < 0.0:
            raise ValueError(
                f"threat radius must be a non-negative finite number, got {radius!r}"
            )
        out.append((cx, cy, r))
    return out


def _seg_dist_sq(ax, ay, bx, by, cx, cy):
    """点 (cx,cy) 到线段 (ax,ay)-(bx,by) 距离的平方。"""
    dx = bx - ax
    dy = by - ay
    l2 = dx * dx + dy * dy
    if l2 <= 0.0:
        return (ax - cx) ** 2 + (ay - cy) ** 2
    t = ((cx - ax) * dx + (cy - ay) * dy) / l2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    px = ax + t * dx - cx
    py = ay + t * dy - cy
    return px * px + py * py


def _cum_lengths(pts):
    cum = [0.0]
    for i in range(1, len(pts)):
        cum.append(cum[-1] + math.hypot(pts[i][0] - pts[i - 1][0],
                                        pts[i][1] - pts[i - 1][1]))
    return cum


def _sample_at(pts, cum, targets):
    """按弧长位置 targets（递增）在折线上插值取点。"""
    out = []
    seg = 0
    last = len(pts) - 2
    for target in targets:
        while seg < last and cum[seg + 1] < target:
            seg += 1
        seg_len = cum[seg + 1] - cum[seg]
        if seg_len <= 0.0:
            out.append(pts[seg])
            continue
        t = (target - cum[seg]) / seg_len
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0
        ax, ay = pts[seg]
        bx, by = pts[seg + 1]
        out.append((ax + (bx - ax) * t, ay + (by - ay) * t))
    return out


def _path_intersects(pts, threats):
    """折线（或单点）是否与任一威胁圆相交（含相切）。"""
    if len(pts) == 1:
        px, py = pts[0]
        for cx, cy, r in threats:
            if (px - cx) ** 2 + (py - cy) ** 2 <= r * r:
                return True
        return False
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        for cx, cy, r in threats:
            if _seg_dist_sq(ax, ay, bx, by, cx, cy) <= r * r:
                return True
    return False


class EscortPath:
    """护送路径：护航点生成 + 威胁规避。"""

    def __init__(self, n, max_offset):
        if isinstance(n, bool) or not isinstance(n, int):
            raise TypeError(f"escort count n must be an integer, got {n!r}")
        if n < 1:
            raise ValueError(f"invalid escort count n={n}: must be >= 1")
        try:
            mo = float(max_offset)
        except (TypeError, ValueError) as exc:
            raise TypeError(
                f"max_offset must be a real number, got {max_offset!r}"
            ) from exc
        if not math.isfinite(mo) or mo <= 0.0:
            raise ValueError(
                f"max_offset must be positive and finite, got {max_offset!r}"
            )
        self.n = n
        self.max_offset = mo

    def points(self, path):
        """沿路径按弧长等距取 self.n 个护航点（含两端点）。"""
        pts = _validate_path(path)
        n = self.n
        if n == 1:
            return [pts[0]]
        cum = _cum_lengths(pts)
        total = cum[-1]
        if total <= 0.0:
            return [pts[0]] * n
        step = total / (n - 1)
        targets = [step * k for k in range(n)]
        targets[-1] = total
        return _sample_at(pts, cum, targets)

    def max_offset_of(self, path):
        """路径各顶点到首末点连线（主路径）的最大距离。"""
        pts = _validate_path(path)
        if len(pts) < 2:
            return 0.0
        ax, ay = pts[0]
        bx, by = pts[-1]
        dx = bx - ax
        dy = by - ay
        line = math.hypot(dx, dy)
        worst = 0.0
        for x, y in pts:
            if line <= 0.0:
                d = math.hypot(x - ax, y - ay)
            else:
                d = abs(dx * (y - ay) - dy * (x - ax)) / line
            if d > worst:
                worst = d
        return float(worst)

    def intersects(self, path, threats):
        """路径是否与任一威胁相交（可测，返回 bool）。"""
        pts = _validate_path(path)
        th = _validate_threats(threats)
        return bool(_path_intersects(pts, th))

    def dodge(self, path, threats):
        """规避：返回不与威胁相交、偏移不超过 max_offset 的新路径。

        代价定义为 (相交段数, 路径长度)，迭代过程中单调下降；
        无法在约束内完成规避时抛出 ValueError。不修改入参。
        """
        pts = _validate_path(path)
        th = _validate_threats(threats)
        if not th or not _path_intersects(pts, th):
            return list(pts)

        total = _cum_lengths(pts)[-1]
        radii = [r for _, _, r in th if r > 0.0]
        margin = min(0.05 * self.max_offset, 1e-3 * max(total, 1.0))
        if radii:
            margin = min(margin, 0.05 * min(radii))
        if margin <= 0.0:
            margin = 1e-9
        step = margin / 3.0
        if total > 0.0 and total / step > _MAX_SAMPLES:
            step = total / _MAX_SAMPLES

        best = None
        best_cost = self._cost(pts, th)
        cur = pts
        for _ in range(_MAX_DODGE_ITERS):
            sampled = self._resample(cur, step)
            pushed = self._push_out(sampled, th, margin)
            cost = self._cost(pushed, th)
            improved = cost < best_cost
            if improved:
                best, best_cost = pushed, cost
                cur = pushed
            else:
                step *= 0.5
            if not _path_intersects(pushed, th):
                best = pushed
                break
        if best is None or _path_intersects(best, th):
            raise ValueError("dodge failed: path still intersects threats")
        if self.max_offset_of(best) > self.max_offset + 1e-9:
            raise ValueError("dodge failed: escort offset exceeds max_offset")
        return best

    # ---- 内部 ----

    @staticmethod
    def _resample(pts, step):
        """按固定弧长步长重采样折线（保留首尾点）。"""
        if len(pts) < 2:
            return list(pts)
        cum = _cum_lengths(pts)
        total = cum[-1]
        if total <= 0.0:
            return [pts[0]]
        count = int(total / step)
        targets = [step * k for k in range(1, count + 1)]
        targets.append(total)
        return [pts[0]] + _sample_at(pts, cum, targets)

    @staticmethod
    def _push_out(pts, threats, margin):
        """将落入威胁圆（半径 + margin）的连续点列沿固定侧向平移出圆。"""
        pts = list(pts)
        n = len(pts)
        for cx, cy, r in threats:
            radius = r + margin
            r2 = radius * radius
            i = 0
            while i < n:
                px, py = pts[i]
                if (px - cx) ** 2 + (py - cy) ** 2 >= r2:
                    i += 1
                    continue
                j = i
                while j + 1 < n:
                    qx, qy = pts[j + 1]
                    if (qx - cx) ** 2 + (qy - cy) ** 2 >= r2:
                        break
                    j += 1
                # 连续落入段 [i..j]：取中点径向作为统一的平移方向
                mx, my = pts[(i + j) // 2]
                vx, vy = mx - cx, my - cy
                vn = math.hypot(vx, vy)
                if vn > 1e-12:
                    dx, dy = vx / vn, vy / vn
                else:
                    # 恰好过圆心：取路径切向的法向（确定性）
                    a = pts[max(i - 1, 0)]
                    b = pts[min(j + 1, n - 1)]
                    tx, ty = b[0] - a[0], b[1] - a[1]
                    tn = math.hypot(tx, ty)
                    if tn > 1e-12:
                        dx, dy = -ty / tn, tx / tn
                    else:
                        dx, dy = 0.0, -1.0
                for k in range(i, j + 1):
                    px, py = pts[k]
                    wx, wy = px - cx, py - cy
                    u = wx * dx + wy * dy
                    kk = r2 - (wx * wx + wy * wy)
                    if kk < 0.0:
                        kk = 0.0
                    t = -u + math.sqrt(u * u + kk)
                    if t > 0.0:
                        pts[k] = (px + t * dx, py + t * dy)
                i = j + 1
        return pts

    @staticmethod
    def _cost(pts, threats):
        """代价 = (与威胁相交的段数, 路径长度)，按字典序比较。"""
        inter = 0
        length = 0.0
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            length += math.hypot(bx - ax, by - ay)
            for cx, cy, r in threats:
                if _seg_dist_sq(ax, ay, bx, by, cx, cy) <= r * r:
                    inter += 1
        return (inter, length)
