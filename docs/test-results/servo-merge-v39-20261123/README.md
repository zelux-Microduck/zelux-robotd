# 舵机功能合入 API39：候选证据（2026-11-23）

状态：代码、Linux自动化、ARM候选构建与本地组件装配完成；未提交/发布/部署，未发真实动作。机制以 [servo-studio-session](../../design/servo-studio-session.md) 为准。

## 验证

- tests.log：duck-control116、duck-ipc-proto54、robotd162、single_instance10、updater_gate7，共349通过；9项原有测试忽略。
- tests.exit、arm-build.exit 均为0；arm-build.log 包含ARM64 robotd及robotctl构建。fmt-final.log 对应 cargo fmt --all -- --check 成功。
- python-focused.log：舵机、代理、合入安全与独立驱动定向92通过；有 pytest asyncio_mode 配置警告，不是失败。
- Studio全部工具测试及js语法检查通过；新增覆盖按钮稳定DOM、滑块在途合并/最终目标、模型数组顺序。
- 跨仓扩大回归曾为250通过/2个既有fan夹具失败，未修改风扇门禁以迎合旧夹具，不宣称全仓全绿。

## 产物

包版本：0.15.0+servo.v39.20261123。package-result.json记录归档与可信清单SHA；source.sha256记录上传源码归档（格式化前）的哈希。实际编译源经rustfmt，四个变动Rust文件已同步回本地。source_revision明确标记c09417b+worktree-servo-v39，不冒用已提交版本。

本地包：target/servo-v39-20261123/zelux-robotd-0.15.0+servo.v39.20261123-arm64.tar.gz（相对仓根）。包含robotd、robotctl、service、ONNX Runtime1.28.0及清单，不是完整磁盘镜像。未上传到远端Release。

镜像锁已匹配可信清单；本地装配目录位于zelux-device-image/build/servo-merge-v39-final-20261123。后续配套交付与固定支撑下单颗HD-1910验证仍必需。请先验证小幅滑块、中位读回、撤销、断连释放，再做批量；未经验证不要启动自主行走。
