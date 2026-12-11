# zelux-robotd

`robotd` 是 ZELUX Microduck 的运动控制服务，运行在机器人主控上。它独占舵机总线，读取关节与 IMU 反馈，执行动作策略，并通过本地 IPC 向设备 Agent 提供运动控制和状态查询。Studio 通过 Agent 发起起身、行走、卸力和舵机调试请求。

## 安装到主控

Orange Pi 的整机安装包由 `zelux-device-image` 提供，包含配套的控制服务、Agent、Studio、驱动和模型。安装步骤见[整机安装说明](https://github.com/zelux-Microduck/zelux-device-image/blob/main/docs/full-release.md)。

## 普通脚 HD1910 的起身与行走

在 Studio 手柄页点一次「站起来」，主控根据机身姿态和关节反馈执行起身。确认站立后，点「开始走」即可启用摇杆。在 Orange Pi Zero 3W、青木 B1 和普通脚 HD1910 的验收样机上，左侧卧、右侧卧、俯卧和仰卧均已完成实机起身。各方向按设备配置启用，验收记录附有这台样机的参数。[控制逻辑](docs/design/hd1910-policy-adapter.md) · [四向起身实机记录](https://github.com/zelux-Microduck/zelux-policies/blob/main/docs/HD1910-GROUND-RECOVERY.md)

## 开发入口

| 要做的事 | 从这里开始 |
| --- | --- |
| 修改运动控制循环、起身或行走交接 | [robotd 源码](robotd/src/) |
| 调整舵机总线和传感器读取 | [duck-control 源码](duck-control/src/) |
| 接入控制指令或读取状态 | [IPC 方法与数据类型](duck-ipc-proto/src/lib.rs) |
| 修改舵机调试或中位校准流程 | [Studio 舵机维护会话](docs/design/servo-studio-session.md) |
| 查找配置项、构建或运行测试 | [配置示例](deploy/robotd.toml) · [开发指南](CONTRIBUTING.md) |

本仓库从 Microduck 运行时的硬件适配分支拆分而来。原始项目、导入版本和许可证见[上游来源记录](UPSTREAM.md)和 [LICENSE](LICENSE)。
