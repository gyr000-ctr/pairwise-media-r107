"""coverpoint 核心 API（初始未实现，仅标准库）。"""


class CoverPoint:
    def __init__(self, sectors, w_cover, w_dist):
        """构造"""
        raise NotImplementedError

    def coverage(self, occ):
        """遮蔽度"""
        raise NotImplementedError

    def score(self, p, enemy):
        """评分"""
        raise NotImplementedError
