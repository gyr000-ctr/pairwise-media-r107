# pathlane

## 题面（可直接粘贴）

车道寻路（多车道图 + 换道代价 + 路径重建）。约束：最短路代价与 Dijkstra 一致（≤1e-9）；换道代价按解析式计入且单调影响路径选择（换道代价增大时路径换道次数不增）；必须重建出完整路径节点序列，其代价和等于最短路代价（≤1e-9）；同代价路径按节点序确定（可复现）；不可达返回 None；1 万节点不超过 600 ms；非法车道与非法边权可区分报错。 工作目录为仓库内的 pathlane/。 验收：cd pathlane && python -m pytest tests -q。 实现只允许使用 Python 标准库。

## 运行方式

```bash
cd pathlane && python -m pytest tests -q
```

初始 15 failed（实现前）。仅使用 Python 标准库。

## 字段

- 所属领域：游戏、图形与多媒体
- 子方向：游戏开发
- 任务类型：Bugfix
- 语言/框架：Python 3, pytest
- 环境可复现等级：无外部依赖
