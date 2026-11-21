# xlerobot_home_service_demo 对照分析

检查的公开版本：`7bcc5a4391f2b458901c4c348c9f3f760bbee733`。
只下载和阅读代码，没有执行上游安装/启动脚本，没有更改机器人运行配置。

## 为什么它能取物递送

语音入口经 ASR、语言意图解析，生成 ExecuteTask 目标。任务节点依次调用定位、
命名地点导航、检测、抓取、找人、接近、播报和递交 action。语言模型不直接生成电机实时控制循环。
`xlerobot_voice/intent.py` 只接受 fetch_deliver 意图，接收人被约束为 nearest_person；
能解析不同物体名并不等于抓取系统能可靠抓取任意物体。

硬件层是 C++ ros2_control 插件，方向/零位标定将编码器转换为 ROS 弧度。
手臂由 JointTrajectoryController 控制；MoveIt 处理机器人模型和规划。
底盘使用 DiffDriveController，并配套轮速推算里程计、TF、SLAM、AMCL 和 Nav2。
它先记录并验证地图里的 table 位姿，再执行导航和末端靠桌，并非临时让模型猜桌子坐标。

抓取提供两条路线：RGB-D 粗定位、MoveIt 预抓取、ACT 近距离接触；或 VLM+SAM2+深度几何
生成顶抓目标，再通过 MoveIt 执行。GPD 是几何路线的另一个候选生成后端。
公开 ACT 权重用 30 条黄色胶棒演示训练；羽毛球属于定性泛化演示，没有证明橘子成功率。
标定文档明确演示抓取臂为右臂，左臂/双臂取物未验证。

## 不能直接照搬的部分

| 项目 | 上游参考机器人 | Sunny 当前环境 |
|---|---|---|
| 底盘 | 改装两轮差速 | 三轮全向，需自己的运动学和里程计 |
| ROS/系统 | Jazzy / Ubuntu 24.04 x86_64 | Humble / Ubuntu 22.04 ARM64 |
| 视觉 | D455 + 右腕 USB 相机 | Gemini 335 + 双腕；当前已验证的是彩色图像链路 |
| 雷达 | LD06 风格雷达 | 既有审计未发现已接入雷达 |
| 推理 | GPU 电脑，参考 RTX 3080 | Jetson + Mac；不能预设上游 GPU 环境可原样迁移 |
| 标定 | 方向、零位、相机、手眼、底盘与抓取对齐 | 已有电机校准 JSON；尚无已验证的完整空间标定 |

不能复制它的轮距/轮径、差速驱动配置、URDF 安装尺寸或相机变换。
本项目也使用 xlerobot_interfaces 包名；迁移应处理包名/接口冲突，不能把两个 workspace
同时叠加后让同一串口被多个控制器接管。

## 当前 bridge 的真实差距

现有服务可以接收短时底盘速度和小幅归一化关节目标，发布状态和相机；说明书不能替代
运动学和任务执行器。前期 autonomy.py/task_node.py/perception.py 是未完成实机部署验证的
后续代码；autonomy.yaml 的导航 commissioned=false、waypoints 和抓取 recipes 为空。
因此目前没有可交付的 fetch-and-deliver 闭环，不能把软件测试通过等同于自主取物验证。

上游也不是取消全部限位：它区分原始观察值和命令编码。bus_system.cpp 在启动姿态超出
命令范围时保留观察、禁止使能，并等待反馈回到范围。应借鉴这一区分及标定流程，而不是
从视频推断它无条件接受任意电机命令。

## 针对“桌上的橘子拿给我”的建议

1. 保持底盘静止，在手臂可达桌面上完成橘子定位、抓取、抬起和放入指定托盘。
   先完成关节方向/零位/弧度映射、URDF、轨迹执行、Gemini 深度/内参/TF、手眼标定。
   建议先评估几何抓取，测量橘子尺寸和夹爪可达范围，不直接假定 ACT 胶棒权重适用。
2. 集成 Humble Nav2、定位/建图和障碍物观测。测量三轮几何，验证里程计和 TF，记录
   table 与交付点，并验证“移动到桌边”。安装 Nav2 本身不会产生这些机器人数据。
   可以研究现有深度相机的观测路线；是否补充雷达应在定位/视野验证后决定。
3. 把两部分组成 FetchAndDeliver 类 action，加入取消、失败处理、抓取验证与递交验证。
   首版使用指定托盘/交付点；后续再增加找人和递到手中的流程。
   Codex 经 ros-mcp 发起任务、读取反馈、选择恢复步骤；本地节点负责连续执行。

抬臂和原地抓取不需要 Nav2。需要跨房间/绕障碍到桌边时，建议集成 Nav2 或等价导航系统。
不需要为使用 URDF、MoveIt 和 Nav2 安装仿真；这些组件也服务于真实机器人。
语音可在任务接口可靠后加入，不是运动能力的前置条件。

## 主要来源

- [上游 README](https://github.com/xujiayuxian-png/xlerobot_home_service_demo)
- [任务状态序列](https://github.com/xujiayuxian-png/xlerobot_home_service_demo/blob/7bcc5a4391f2b458901c4c348c9f3f760bbee733/ros2_ws/src/xlerobot_task/xlerobot_task/flow.py)
- [语音意图到任务](https://github.com/xujiayuxian-png/xlerobot_home_service_demo/blob/7bcc5a4391f2b458901c4c348c9f3f760bbee733/ros2_ws/src/xlerobot_voice/xlerobot_voice/task_adapter.py)
- [控制器配置](https://github.com/xujiayuxian-png/xlerobot_home_service_demo/blob/7bcc5a4391f2b458901c4c348c9f3f760bbee733/ros2_ws/src/xlerobot_bringup/config/platform_controllers.yaml)
- [标定文档](https://github.com/xujiayuxian-png/xlerobot_home_service_demo/blob/7bcc5a4391f2b458901c4c348c9f3f760bbee733/docs/en/calibration.md)
- [抓取路线](https://github.com/xujiayuxian-png/xlerobot_home_service_demo/blob/7bcc5a4391f2b458901c4c348c9f3f760bbee733/docs/en/grasping.md)
- [场地建图](https://github.com/xujiayuxian-png/xlerobot_home_service_demo/blob/7bcc5a4391f2b458901c4c348c9f3f760bbee733/docs/en/mapping.md)
- [Nav2 机器人接入要求](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/)
- [MoveIt Humble 机器人模型要求](https://moveit.picknik.ai/humble/doc/examples/urdf_srdf/urdf_srdf_tutorial.html)
