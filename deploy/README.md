# ZELUX 主控部署

Orange Pi 用户从 `zelux-device-image` 下载整机发行包和校验文件，按指南校验、解包、运行包内的安装器。这个包配套交付 Studio、Agent、robotd、设备驱动和模型。[整机安装指南](https://github.com/zelux-Microduck/zelux-device-image/blob/main/docs/full-release.md)

本目录的 [`robotd.toml`](https://github.com/zelux-Microduck/zelux-robotd/blob/main/deploy/robotd.toml) 是运动控制器配置示例。已安装设备的主板、舵机和 IMU 设置以该设备的配置为准。

## Microduck 上游部署资料

原文记录了 Radxa 开发板的 provision 脚本、开发签名、更新流程和日志留存。文中的 `DUCK_TOKEN` 用于访问当时的上游私有仓库，`/var/log` 位于 zram 的结论来自原文测试的镜像。日志持久化的测试条件见[上游日志记录](https://github.com/pollen-robotics/microduck/blob/b315ae46bb6df8e12e8b35ab6e6969dc3768ef67/deploy/README.md#where-logs-go-and-what-survives-a-reboot)，部署全流程见[对应版本的上游部署说明](https://github.com/pollen-robotics/microduck/blob/b315ae46bb6df8e12e8b35ab6e6969dc3768ef67/deploy/README.md)。
