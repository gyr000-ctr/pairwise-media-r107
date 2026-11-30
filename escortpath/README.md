# escortpath

## 题面（可直接粘贴）

护送路径（护航点 + 威胁规避）。约束：护航点沿路径等距且与解析式 ≤1e-9；规避后路径代价下降（单调）；规避不得使路径与障碍相交（可测）；护航点到主路径最大距离有上界；1 万点不超过 700 ms；非法护航数可区分报错。 工作目录为仓库内的 escortpath/。 验收：cd escortpath && python -m pytest tests -q。 实现只允许使用 Python 标准库。

## 运行方式

```bash
cd escortpath && python -m pytest tests -q
```

初始 15 failed（实现前）。仅使用 Python 标准库。

## 字段

- 所属领域：游戏、图形与多媒体
- 子方向：游戏开发
- 任务类型：Bugfix
- 语言/框架：Python 3, pytest
- 环境可复现等级：无外部依赖
