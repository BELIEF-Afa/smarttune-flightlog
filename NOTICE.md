# 来源与第三方声明（NOTICE）

## 1. 本项目自己的代码

| 部分 | 说明 | 许可 |
| --- | --- | --- |
| SmartTune（`src/smarttune/`） | 调参体检、报告渲染、Web 界面、事故判读接线 | MIT |
| 事故判读引擎 `fla`（`src/fla/`） | 同一作者的 flightlog-autopsy 0.2.0，原样 vendor 进仓库（未改判读逻辑），MIT | MIT |

两者为同一作者，故合并分发。`fla` 的 `web/app.py`（依赖 fastapi）已移除，其余保留。

## 2. 运行时依赖（第三方，不随包分发）

| 依赖 | 用途 | 许可 |
| --- | --- | --- |
| `numpy` | 数值计算 | BSD-3-Clause |
| `pymavlink` | 解析 ArduPilot `.bin` / `.log`（`fla` 的读取器使用） | LGPL-3.0 |
