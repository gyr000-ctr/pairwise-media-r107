"""pathlane 核心 API（初始未实现，仅标准库）。"""


class PathLane:
    def __init__(self, lanes, change_cost):
        """构造"""
        raise NotImplementedError

    def link(self, a, b, cost):
        """连边"""
        raise NotImplementedError

    def shortest(self, s, t):
        """最短路"""
        raise NotImplementedError
