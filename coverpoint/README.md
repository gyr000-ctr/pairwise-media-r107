# coverpoint

## 题面（可直接粘贴）

掩体点评估（遮蔽方向 + 距离惩罚）。约束：遮蔽角覆盖与解析式 ≤1e-9 且按方向扇区计数；评分含遮蔽度与距离两项且权重和为 1（≤1e-12）；暴露方向上的分数必须更低（可测）；无掩体时返回 None；1 万点不超过 500 ms；非法扇区数可区分报错。 工作目录为仓库内的 coverpoint/。 验收：cd coverpoint && python -m pytest tests -q。 实现只允许使用 Python 标准库。

## 运行方式

```bash
cd coverpoint && python -m pytest tests -q
```

初始 15 failed（实现前）。仅使用 Python 标准库。

## 字段

- 所属领域：游戏、图形与多媒体
- 子方向：游戏开发
- 任务类型：Bugfix
- 语言/框架：Python 3, pytest
- 环境可复现等级：无外部依赖
