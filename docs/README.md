# ZELUX 运动控制文档

在 Orange Pi 上安装或升级整机软件，请使用 `zelux-device-image` 的 ARM64 发行包。Studio、设备 Agent、运动控制器、驱动和模型的安装步骤都在同一份指南里。[整机安装指南](https://github.com/zelux-Microduck/zelux-device-image/blob/main/docs/full-release.md)

## ZELUX 控制器与验收

| 要查的问题 | 文档 |
| --- | --- |
| Studio 如何发起起身、行走、停止和卸力？ | [驾驶会话](design/driver-control-session.md) · [HD1910 策略与起身交接](design/hd1910-policy-adapter.md) |
| 哪些躺姿已在实机上起身？ | [四向起身验收](https://github.com/zelux-Microduck/zelux-policies/blob/main/docs/HD1910-GROUND-RECOVERY.md)记录了 Orange Pi Zero 3W、青木 B1、普通脚 HD1910 样机的配置和逐方向表现。[最初的方案](ideas/hd1910-ground-recovery.md)保留了当时的验证目标。 |
| 总线由谁持有，中位和关节 ID 如何处理？ | [控制循环及硬件后端](design/robotd-design.md) · [舵机维护会话](design/servo-studio-session.md) · [左右腿 ID 映射](design/servo-leg-id-mapping.md) |
| IMU 从哪里读，B1 用什么单位？ | [IMU 接口](design/zelux-imu-decoupling.md) · [共享总线与安装方向](design/imu-dxl-adaptation-plan.md) · [B1 1030 固件实机验收](qingmu-b1.md) |
| HD1910 的执行链与参考实现有哪些差异？ | [执行链对齐记录](design/hd1910-runtime-alignment.md) |
| 中位读回、配置写入问题是怎样定位的？ | [HD1910 中位读回修复](design/servo-center-readback-fix-20261123.md) · [IMU 配置写入与部署修复](design/deployment-imu-write-fixes-20261118.md) |
| 如何核对一次验证的范围？ | [IMU 阶段目标](design/imu-unified-delivery-goal.md) · [测试计划](test-plan/) · [测试记录与附件](test-results/)。各记录分别注明主机、模拟设备、总线台架或实机条件。 |

仓库职责和开发入口见[项目首页](../README.md)。下方文档随 Microduck 硬件适配分支引入，原始项目、快照和许可证见[来源记录](../UPSTREAM.md)。

## 上游设计参考

| Microduck 机制 | 设计文档 |
| --- | --- |
| 服务、IPC 与状态所有权 | [运行时架构](design/architecture.md) · [控制循环及 ZELUX 后续适配](design/robotd-design.md) |
| 签名更新、重启与回滚 | [更新器](design/updater-design.md) · [重启顺序](design/restart-order.md) · [启动恢复](design/boot-recovery-net.md) |
| 模型格式、发布渠道与推理 | [策略渠道](design/policy-channel-design.md) · [上游 manifest 格式](policy-manifest.md) · [循环神经网络策略](recurrent-policies.md) |
| 手机配置、远程访问与视频 | [BLE 配置路径](design/app-path-design.md) · [上游手机应用](design/mobile-app.md) · [远程访问](design/remote-access-design.md) · [WebRTC 会话](design/remote-webrtc.md) · [网页控制台](design/webrtc-console.md) |
| 仿真与行为设计 | [MuJoCo 架构](design/simulation.md) · [自主行为构想](ideas/autonomous_behavior.md) |

## 上游操作与历史记录

- **上游机器人操作**包括 [`robotctl`](robot/cheatsheet.md)、[手柄配对](robot/pair-a-gamepad.md)、[开发板命令](robot/cheatsheet-dev.md)、[开发构建推送](robot/dev-push.md)、[仿真操作](robot/simulation.md)、[蓝牙客户端](robot/duckctl.md)和[远程应用 FAQ](faq.md)。历史 Radxa 安装流程见[开发板安装](robot/install-dev.md)和[手工安装](robot/install-by-hand.md)。
- **上游实验**包括 [Radxa 控制循环](project/slice-2-bringup.md)、[视频编码](project/media-bringup.md)、[RK3566 NPU](project/npu-bringup.md)、[手柄配对](project/pad-minimal-pairing.md)、[空闲 CPU](project/idle-cpu.md)和[头部传感器的 CPU 开销](project/tof-on-demand.md)。数据和结论对应各文记录的设备与条件。
- **上游项目记录**包括[路线图](project/roadmap.md)、[安装路径复盘](project/install-path-gap.md)和[蓝牙更新](project/update-over-ble.md)。[签名 CI 说明](project/ci-setup.md)单独列出了本仓库在 2026-12-03 核对的配置。
