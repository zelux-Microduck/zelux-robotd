# robotd 签名工作流与配置记录

本仓库保留了 Microduck 运行时组件的构建、签名和发布工作流。开发构建读取仓库级开发密钥，发行构建和晋级工作流从 `release` 环境读取发行密钥。工作流定义见[开发构建](../../.github/workflows/dev.yml)、[发行构建](../../.github/workflows/_build-release.yml)和[晋级流程](../../.github/workflows/_promote-release.yml)。

## ZELUX 仓库核对记录（2026-12-03）

| 配置项 | 当时的结果 |
| --- | --- |
| `MINISIGN_SECRET_KEY`、`MINISIGN_PASSWORD` | 当时尚未配置 `release` 环境和这两项 secret。 |
| `MINISIGN_DEV_SECRET_KEY` | 当时缺少开发签名 secret，开发签名工作流因此失败。 |
| `MINISIGN_PUBLIC_KEY` | 当时已配置为仓库变量。 |

## 上游发布设计

原文记录的是 Pollen Robotics 当时的仓库权限、发布审批、密钥保管和轮换约定。这些安排对应上游团队。完整设计见[对应版本的 CI 原文](https://github.com/pollen-robotics/microduck/blob/382628e85af5463074c77c03f6c1cb8aa000538e/docs/project/ci-setup.md)。ZELUX 用户下载整机发行包、核对校验文件和安装软件的步骤见[整机安装指南](https://github.com/zelux-Microduck/zelux-device-image/blob/main/docs/full-release.md)。
