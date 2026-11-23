# HD-1910 bit15 中位校准修复验证（2026-11-23）

源码实现与适用范围见 ../../design/servo-studio-session.md 和 ../../design/servo-center-readback-fix-20261123.md。此前 servo-merge-v39-20261123 的候选包与测试是历史记录，不代表包含本次修复。

- Python 定向回归：116 passed，26 subtests passed；包含两套驱动、全圈公式、24 号现场 1956/+46/-46、10 号 0x8063/-99 恢复、备份格式/归档与 CAD telemetry。
- Linux Rust：350 passed，9 ignored，0 failed；robotd、duck-control、duck-ipc-proto 及所选集成测试。
- ARM robotd、robotctl release 构建成功，退出码 0。
- Studio 全部 tools/test*.mjs 与 servos 页面语法检查通过。
- 本轮远端独立构建目录：/home/qing/hd1910-bit15-fix-20261123.zn1JPX/source。
- 原始日志在本地忽略目录 target/hd1910-bit15-fix-20261123/；不提交连接脚本或凭据。

未进行设备部署或真实舵机校准验收；未重新制作正式发布包，不能把源码推送当成设备升级。需要配套更新 robotd、Agent、独立驱动，并更新 Studio 的恢复归档提示。恢复要求固定支撑、维护接管和卸力，优先单颗验证，不手工清除备份。已有候选哈希不得未经重新打包验证就作为本次修复制品。
