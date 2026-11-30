"""pathlane 核心 API（仅标准库）。

多车道图上的最短路：
- 节点为 (lane, pos) 二元组，lane 为 [0, lanes) 的整数。
- link(a, b, cost) 建立无向边（重复连边保留最小代价）。
- 同一 pos 上相邻车道之间存在隐式换道边，代价为 change_cost
  （跨 k 条车道的解析代价即 k * change_cost，按相邻步累计）。
- 换道边仅在两端节点均已通过 link 加入图时存在。
- shortest 使用 Dijkstra，同代价路径按节点序列字典序取最小（可复现）。
"""

import heapq
import math

__all__ = ["PathLane"]


def _is_num(x):
    return not isinstance(x, bool) and isinstance(x, (int, float))


class PathLane:
    def __init__(self, lanes, change_cost):
        if isinstance(lanes, bool) or not isinstance(lanes, int) or lanes < 1:
            raise ValueError("invalid lanes: %r" % (lanes,))
        if not _is_num(change_cost):
            raise ValueError("invalid change cost: %r" % (change_cost,))
        cc = float(change_cost)
        if not math.isfinite(cc) or cc < 0.0:
            raise ValueError("invalid change cost: %r" % (change_cost,))
        self._lanes = lanes
        self._change_cost = cc
        self._adj = {}      # node -> {neighbor: cost}
        self._nodes = set()

    # ------------------------------------------------------------------
    # 校验
    # ------------------------------------------------------------------
    def _check_node(self, node):
        try:
            lane, pos = node
        except (TypeError, ValueError):
            raise ValueError("invalid node: %r" % (node,))
        if (isinstance(lane, bool) or not isinstance(lane, int)
                or not 0 <= lane < self._lanes):
            raise ValueError("invalid lane: %r" % (lane,))
        return (lane, pos)

    @staticmethod
    def _check_cost(cost):
        if not _is_num(cost):
            raise ValueError("invalid cost: %r" % (cost,))
        w = float(cost)
        if not math.isfinite(w) or w < 0.0:
            raise ValueError("invalid cost: %r" % (cost,))
        return w

    # ------------------------------------------------------------------
    # 建图
    # ------------------------------------------------------------------
    def link(self, a, b, cost):
        """连边（无向）。非法车道与非法边权分别报不同的 ValueError。"""
        na = self._check_node(a)
        nb = self._check_node(b)
        w = self._check_cost(cost)
        self._nodes.add(na)
        self._nodes.add(nb)
        for u, v in ((na, nb), (nb, na)):
            nbrs = self._adj.setdefault(u, {})
            if v not in nbrs or w < nbrs[v]:
                nbrs[v] = w
        return True

    # ------------------------------------------------------------------
    # 查询
    # ------------------------------------------------------------------
    def nodes(self):
        """图中节点数。"""
        return len(self._nodes)

    def change_cost(self):
        """换道代价（float）。"""
        return self._change_cost

    def distance(self, s, t):
        """最短代价（float）；不可达返回 None。"""
        ns = self._check_node(s)
        nt = self._check_node(t)
        if ns == nt:
            return 0.0
        dist, _ = self._dijkstra(ns)
        if nt not in dist:
            return None
        return float(dist[nt])

    def shortest(self, s, t):
        """最短路节点序列（含端点）；不可达返回 None。"""
        ns = self._check_node(s)
        nt = self._check_node(t)
        if ns == nt:
            return [ns]
        dist, parent = self._dijkstra(ns)
        if nt not in dist:
            return None
        return self._path_to(nt, parent)

    # ------------------------------------------------------------------
    # Dijkstra（隐式换道边 + 字典序 tie-break）
    # ------------------------------------------------------------------
    def _neighbors(self, u, out):
        adj = self._adj
        nbrs = adj.get(u)
        if nbrs:
            out.extend(nbrs.items())
        lane, pos = u
        nodes = self._nodes
        if lane > 0:
            v = (lane - 1, pos)
            if v in nodes:
                out.append((v, self._change_cost))
        if lane + 1 < self._lanes:
            v = (lane + 1, pos)
            if v in nodes:
                out.append((v, self._change_cost))
        return out

    def _dijkstra(self, s):
        dist = {s: 0.0}
        parent = {s: None}
        heap = [(0.0, 0, s)]
        counter = 1
        push = heapq.heappush
        pop = heapq.heappop
        out = []
        while heap:
            d, _, u = pop(heap)
            if d != dist.get(u):
                continue  # 过期堆项
            del out[:]
            self._neighbors(u, out)
            for v, w in out:
                nd = d + w
                dv = dist.get(v)
                if dv is None or nd < dv:
                    dist[v] = nd
                    parent[v] = u
                    push(heap, (nd, counter, v))
                    counter += 1
                elif nd == dv and self._lex_smaller(u, v, parent):
                    # 同代价：保留节点序列字典序更小者
                    parent[v] = u
                    push(heap, (nd, counter, v))
                    counter += 1
        return dist, parent

    @staticmethod
    def _path_to(u, parent):
        path = []
        while u is not None:
            path.append(u)
            u = parent[u]
        path.reverse()
        return path

    def _lex_smaller(self, u, v, parent):
        """path(u)+[v] 是否严格小于当前 path(v)（且不含环）。"""
        cand = self._path_to(u, parent)
        if v in cand:
            return False  # 只考虑简单路径，避免零代价环导致不收敛
        cand.append(v)
        return cand < self._path_to(v, parent)
