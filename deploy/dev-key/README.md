# Microduck 开发签名公钥

[`team.dev.pub`](team.dev.pub) 随上游 Microduck 运行时引入。其更新器只有在设备信任这个开发公钥、且 `allow_dev_keys` 已启用时，才接受对应的开发签名。上游将它与[发行公钥](../trusted_keys/)分开存放。

本仓库的签名工作流和有日期的配置检查见 [CI 说明](../../docs/project/ci-setup.md)。Orange Pi 用户安装整机软件请使用 [ZELUX 安装指南](https://github.com/zelux-Microduck/zelux-device-image/blob/main/docs/full-release.md)。
