# Sunny XLeRobot Agent：ROS 工作空间

本项目把本地 AI 客户端通过 MCP、ROS 2 接到真实 XLeRobot。主要工作包括 Feetech 电机桥接、本地命令执行和反馈、停止与诊断，以及独立相机节点。模型负责工具决策，Jetson 负责实际电机通信。

本仓库不包含完整 LeRobot fork、模型权重或可直接套用的实机校准。运行配置是模板，真实运动默认未批准。

## 阅读顺序

1. [硬件与配置要求](docs/hardware.md)：固定双总线结构、电机 ID、相机与校准。
2. [完整复现步骤](docs/quickstart.md)：软件安装、构建、测试、Jetson 与 Mac 分端启动。
3. [故障排查](docs/troubleshooting.md)。
4. [实验模块与路线图](docs/experimental.md)。
5. [发布副本验证范围](docs/validation.md)。

先完成不接硬件的软件验证，再完成相机与 Codex 的视觉交互，最后才接入匹配的电机硬件。导航、自主抓放与交付尚未完成端到端实机验收；ACT 是后续计划。

`local/` 存放你自己的配置，不提交 Git。`build/`、`install/`、`log/` 和测试缓存均可生成，不属于源码。`test/fake_backend.py` 等仅是测试替身，不是生产仿真入口。

详细背景、架构、贡献和目录说明见 [English README](README.md)。
