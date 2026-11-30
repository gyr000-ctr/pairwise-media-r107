# waypointgraph

## 题面（可直接粘贴）

路点图（可见性连边 + 跨层连接）。约束：连边由视线可见性判定且与逐段遮挡测试一致（≤1e-12）；跨层连接代价按高度差解析计入（≤1e-9）；图必须连通性可查（分量数可测）；重复连边不产生重边；1 万路点不超过 700 ms；非法路点可区分报错。 工作目录为仓库内的 waypointgraph/。 验收：cd waypointgraph && python -m pytest tests -q。 实现只允许使用 Python 标准库。

## 运行方式

```bash
cd waypointgraph && python -m pytest tests -q
```

初始 15 failed（实现前）。仅使用 Python 标准库。

## 字段

- 所属领域：游戏、图形与多媒体
- 子方向：游戏开发
- 任务类型：Bugfix
- 语言/框架：Python 3, pytest
- 环境可复现等级：无外部依赖
