"""aggroshare 核心 API（初始未实现，仅标准库）。"""


class AggroShare:
    def __init__(self, total):
        """构造"""
        raise NotImplementedError

    def weights(self, tanks):
        """权重"""
        raise NotImplementedError

    def share(self, tanks):
        """分摊"""
        raise NotImplementedError
