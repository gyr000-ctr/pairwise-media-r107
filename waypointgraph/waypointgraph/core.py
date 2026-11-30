"""waypointgraph 核心 API（初始未实现，仅标准库）。"""


class WaypointGraph:
    def __init__(self,) :
        """构造"""
        raise NotImplementedError

    def add(self, p):
        """加路点"""
        raise NotImplementedError

    def connect(self):
        """建边"""
        raise NotImplementedError

    def components(self):
        """连通分量"""
        raise NotImplementedError
