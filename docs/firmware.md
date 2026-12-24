# Sequential hardware checks on Windows

[English](firmware.md) | [简体中文](firmware_ZH.md)

To restore the factory demo, use the [factory image](../firmware/README.md). To try just one example, use the [quick start](../README.md). The [Windows tool](../.github/scripts/Flash-CI-Firmware.cmd) is for checking the full set of examples on one board.

1. Install Git, GitHub CLI and Python with esptool. Sign in to GitHub CLI and check out a clean branch with one open, ready-for-review pull request. Its head commit must match your checkout.
2. Run **Build** manually on that branch with **examples** set to **all**. The tool requires a successful manual run for the exact commit. Pull request builds can contain a merge commit.
3. Back up the board and connect it over USB. From the repository root, run `.github\scripts\Flash-CI-Firmware.cmd -ListOnly` to inspect the queue, then run it without the option to open the tool. If it cannot identify a single Espressif USB serial device, pass `-Port PORT` with the correct port.
4. Select **Flash current**. The tool checks package identity, file sizes, checksums and address ranges before writing the binaries. Check the board against the example README before selecting **Mark PASS and flash next**.

The tool saves progress for the current commit. A new commit starts a new queue. For the archive format and individual scripts, see the [firmware package guide](https://github.com/waveshareteam/esp32-repo-template/blob/v1/docs/release.md).
