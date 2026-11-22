# 舵机首次维护入口修复（API v38）

日期：2026-11-22。状态：代码、Linux 自动化测试及 ARM 候选包完成，未部署、未执行真机动作。

## 根因与修复

实际日志显示总线、IMU 与控制环正常，策略模型文件缺失，机器人未归位。旧维护入口要求归位且直立，阻断首次调舵机。现将维护条件与正常运动就绪条件分开，详见 [机制文档](../../design/servo-studio-session.md)。

Studio 支撑确认贯穿 Agent、HAL 与独立驱动（1.4.0），传入 robotd API v38。未归位/倒地必须确认支撑；运动/归位中、关机、未取得或超过 250ms 未更新的总线反馈仍拒绝。进入不自动加力、归位或启动策略。退出等待新鲜采样并重置首拍目标；不重放旧目标。独立包与内置驱动均保持 robotd 为 UART 唯一控制者。

## 构建与测试

- 构建机：192.168.2.110；认证前验证用户提供的 ED25519 主机指纹。未访问机器人设备。
- 独立源码快照：/home/qing/servo-v38-20261122.4ZZcF5/source.tgz；SHA256 见 source.sha256。快照排除 Git、target 与 CodeGraph；使用前一阶段 target 缓存增量构建，源码是本阶段独立快照。
- Linux cargo test --locked -p robotd -p duck-ipc-proto -p duck-control：347 项通过，9 项 ORT 相关忽略，0 失败。明细：duck-control 115，协议 53，robotd 162，single_instance 10，updater_gate 7。见 tests.log 与 tests.exit。
- 新增回归覆盖未归位/倒地支撑确认、运动/关机/缺失反馈/过期反馈不可绕过、严格 bool 与默认不确认。已有租约鉴权、冲突控制和断连清理回归继续通过。
- ARM cargo board --locked -p robotd -p robotctl --bins：通过。见 arm-build.log、arm-build.exit。格式检查初次发现格式差异，已按 rustfmt 整理，复查通过，见 fmt-final.log；不把初次 fmt.log 表述为通过。
- Windows 独立驱动完整 pytest：29 项通过；Agent 舵机专项 19 项通过，覆盖独立包默认工厂、内置回退、支撑标志链路与字符串不得冒充确认。JS 语法检查通过；新增前端入口确认/取消回归通过，现有 IMU 状态/DOM 和风扇 DOM 回归均通过。
- device-image robotd 交付集成测试：6 项运行，其中 5 项通过、1 项平台跳过；发布锁校验通过。下载后的 ARM 包再次在本地验证全文件摘要、ELF 与新组件锁一致。
- 本阶段未重跑 Agent 全量；上阶段风扇跨层用例的 PWM 校验/Windows fcntl 问题不在本修复范围，不据此宣称整个工作区测试全绿。

## 新候选包与配套

- ARM 候选包：target/servo-v38-20261122/zelux-robotd-0.15.0+servo.v38.20261122-arm64.tar.gz。
- 包 SHA256：b1ae6d0abbe8003b00f23bfdd3e999a229bd2953eb2487e5b3682cf4f798d80a。
- 清单 SHA256：afc7da5c93fd708ab0ce0b079642bd316140d0b058b08b4c5fc570ba83c64fcf。
- 下载后重新计算包摘要与远程一致。清单验证覆盖 ARM ELF、robotd/robotctl、ORT 原生库、systemd 与初始配置。不是完整镜像、不是已发布版本。
- device-image 组件锁已同步新 robotd、清单哈希与 drivers 1.4.0；需重新组装当前 Studio、Agent、drivers 与 robotd，不能仅部署前端或继续用 v37 二进制。
- 策略文件 velstand.onnx 缺失是独立部署问题，本次没有伪造策略可用或触发归位。

## 待真机验收

按 [当前验收计划](../../test-plan/servo-studio-session-acceptance.md) 的 API v38 部分操作：固定支撑、取消/确认入口、只读反馈、UART 唯一所有者、结束与断连不回放旧目标。后续调节会使舵机运动，应由操作员在支撑与清空危险区域后执行。本轮未提交、推送或部署。
