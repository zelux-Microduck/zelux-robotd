# Microduck 发行签名公钥

本目录包含随 Microduck 运行时引入的 [`release-1.pub`](release-1.pub)、[`release-2.pub`](release-2.pub) 和 [`release-3.pub`](release-3.pub)。上游更新器从 `trusted_keys_dir` 读取受信任公钥。上游发行设计给后两把公钥安排了轮换用途。[更新器配置](../updater.toml) · [上游密钥设计](https://github.com/pollen-robotics/microduck/blob/ef9162bb0188ace4de505e3fac52e2e4d6a19108/deploy/trusted_keys/README.md)

ZELUX 仓库签名工作流的配置记录见 [CI 说明](../../docs/project/ci-setup.md)。Orange Pi 整机包的校验和安装步骤见[整机安装指南](https://github.com/zelux-Microduck/zelux-device-image/blob/main/docs/full-release.md)。
