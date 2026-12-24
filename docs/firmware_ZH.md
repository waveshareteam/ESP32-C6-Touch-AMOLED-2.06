# 在 Windows 上逐项验板

[English](firmware.md) | [简体中文](firmware_ZH.md)

恢复开箱演示请使用[出厂固件](../firmware/README_ZH.md)。体验单个示例请参阅[快速开始](../README_ZH.md)。需要在同一块板上逐项检查全部示例时，可以使用 [Windows 验板工具](../.github/scripts/Flash-CI-Firmware.cmd)。

1. 安装 Git、GitHub CLI 及带 esptool 的 Python 环境，登录 GitHub CLI。当前分支的工作区应干净，且仅有一个开放、非草稿的拉取请求，其最新提交必须与本地 HEAD 一致。
2. 在该分支手动运行 **Build**，将 **examples** 设为 **all** 并等待成功。工具只接受与当前提交完全一致的手动构建，拉取请求构建可能包含合并提交。
3. 备份板上数据并通过 USB 连接开发板。在仓库根目录运行 `.github\scripts\Flash-CI-Firmware.cmd -ListOnly` 查看队列，去掉选项后运行即可打开工具。若无法识别唯一的乐鑫 USB 串口设备，用 `-Port PORT` 指定实际端口。
4. 选择 **Flash current**。工具会核对固件包身份、文件大小、校验值和地址范围。按示例说明检查板上现象，确认通过后选择 **Mark PASS and flash next**。

工具按提交保存进度。切换到其他提交后会重新开始。固件包结构和单独烧录脚本见[固件包说明](https://github.com/waveshareteam/esp32-repo-template/blob/v1/docs/release.md)。
