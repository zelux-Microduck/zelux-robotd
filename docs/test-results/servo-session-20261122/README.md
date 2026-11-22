# 舵机调试会话：Linux 验证与 ARM 候选包

日期：2026-11-22。结论：代码阶段的 Linux 验证和 ARM 构建完成，尚未部署，真机验收待执行。

## 范围与来源

- robotd 始终独占 UART，Studio 经 Device Agent 使用 `robot.servoSession` API v37；没有恢复 Agent 直接打开串口的降级路径。
- robotd 基线：`5b9bde68234a66dd31dc0e3a1952615caca7c218` 加当前未提交工作树；Agent 基线：`1065dab1d62d48fec302ff0518979f0d1e3b8373` 加当前未提交工作树。不是上述基线提交本身的发布。
- 构建输入为独立源码快照，排除 `.git`、`.codegraph`、`target`；快照 SHA256：`e0257a0ca7cf3a880fa8358e71a419b89ebb40f4420f2c8c3cde0baa1e9e78a3`。构建机保留 `source.tgz`。本报告后续文档更新不在该源码快照中。
- 用户经可信终端提供的 ED25519 指纹与 SSH 返回值一致后才认证；没有关闭主机校验。构建目录：`/home/qing/servo-v37-20261122.VQPfq0`。未修改或删除此前构建目录，未操作机器人服务。

## 验证结果

Linux x86_64 执行 `cargo test --locked -p robotd -p duck-ipc-proto -p duck-control`，退出码 0：

| 测试集 | 通过 | 忽略 |
| --- | ---: | ---: |
| duck-control 单元测试 | 115 | 0 |
| recurrent_policy | 0 | 8 |
| duck-ipc-proto | 52 | 0 |
| robotd 单元测试 | 161 | 1 |
| single_instance 集成测试 | 10 | 0 |
| updater_gate 集成测试 | 7 | 0 |
| 合计 | 345 | 9 |

9 个忽略项均要求 ONNX Runtime，未执行，不计为通过。完整输出见 [tests.log](tests.log)。本轮没有宣称策略推理测试已通过。

Windows Agent 全量 unittest：运行 165 项，163 项通过、2 项可选驱动测试跳过。舵机代理专项 8 项全部通过，包括禁止生产模式直连 UART、初始快照失败释放、拒绝不支持协议以及确认标志传递。

ARM 发布构建：`cargo board --locked -p robotd -p robotctl --bins`，退出码 0，目标 `aarch64-unknown-linux-gnu.2.31`；`readelf` 确认 AArch64 ELF。见 [arm-build.log](arm-build.log)。

使用已有 QEMU 与 ARM sysroot 执行本次 ARM 程序：`robotd --help`、`robotctl --version` 可运行；假设备模式的 IPC 返回 API 37 和 `feetech-sts`，初始会话 inactive，并拒绝未归位设备开始维护。见 [arm-smoke-safe.log](arm-smoke-safe.log)。没有访问物理 UART。

首次扩展烟测错误地期待未归位的假设备直接 begin，遭安全门禁拒绝后脚本失败。失败记录保留于 [arm-smoke.log](arm-smoke.log)；随后按正确预期重跑通过。未为满足烟测放宽安全门禁。此烟测不证明完整 ARM 会话生命周期或硬件控制正常；生命周期的自动化证据来自 Linux robotd 测试，真机步骤仍待执行。

## 候选包

- 名称：`zelux-robotd-0.15.0+servo.v37.20261122-arm64.tar.gz`。
- 本地位置：`target/servo-v37-20261122/`（构建产物目录，不提交 Git）。
- 包 SHA256：`a97c16efc26488070a571fbf50cd52446383ae45d4d2e51f70c85ca51f7c1563`。
- manifest SHA256：`08083a7fbbf4aac4bec93654bc851d1cd56a78ba74af2e3d9ad373cb575f4078`。
- 包含 `robotd`、`robotctl`、systemd 单元、初始 Feetech/qingmu-a1 配置及 ARM ONNX Runtime 1.28.0 和来源信息；不包含 Device Agent/Studio，也不是完整设备镜像。下载后的包摘要已与构建机输出比对。
- ONNX wheel 沿用此前来源记录，打包器重新检查固定 SHA256 `8d66f9ceb29909c70839e4e4fb3435c7b490050d8f162bd5f3aba4ca01ee517f` 与源码版本约束；包内文件清单验证通过。见 [package-result.json](package-result.json)。未执行本包 ORT 的实际推理测试。
- 这是工作树候选包，不是已发布版本；没有修改 device-image 的组件锁、发布或部署到设备。配套 Agent 必须使用当前会话代理代码。

## 下一步：统一真机验收

按 [servo-studio-session-acceptance.md](../../test-plan/servo-studio-session-acceptance.md) Phase B–D 执行：保留旧包用于回退，配套部署 robotd 与 Agent，检查 UART 唯一所有者，再测开始/结束、竞争控制拒绝、断连清理和重新接管。机器人须固定支撑、静止，避免危险 EEPROM 改写和运动指令。未经真机验收，不能把本阶段报告表述为整机全部通过。
