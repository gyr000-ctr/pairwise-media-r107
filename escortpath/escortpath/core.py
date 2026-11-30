"""escortpath 核心 API（初始未实现，仅标准库）。"""


class EscortPath:
    def __init__(self, n, max_offset):
        """构造"""
        raise NotImplementedError

    def points(self, path):
        """护航点"""
        raise NotImplementedError

    def dodge(self, path, threats):
        """规避"""
        raise NotImplementedError
