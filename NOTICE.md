# 来源

| 内容 | 来源 | 版本 | 许可 |
|---|---|---|---|
| `upstream/` | pollen-robotics/microduck | 子模块指针（见 `git submodule status`） | Apache-2.0 |
| `policies/openmd-v2/` 描述的模型（不在本仓库，打包时从 `microduck-training/exports/openmd-v2` 拷入） | JoyandAI/microduck_rl `policies/` | f8edf071 | Apache-2.0，包里附许可证全文 |
| 安装包里的 `ort/libonnxruntime.so.1.28.0`（不在本仓库，打包时下载并按哈希校验） | Microsoft ONNX Runtime，PyPI `onnxruntime` 1.28.0 aarch64 wheel | 1.28.0 | MIT，包里附许可证全文 |
| `firmware/package/ble/s10-pad.py` 里 S10 的协议（UUID、8 字节输入帧、广播里的按键掩码） | CodexPad/codex_pad_bleak_lib（官方公开库，只取协议常量，代码是我们自己写的） | 2026-10-13 | MIT |
| 安装包里的 `ble/vendor/`（不在本仓库，打包时下载并按哈希校验） | PyPI：bleak 3.1.0、dbus-fast 5.2.0、typing_extensions 4.16.0 | 见左 | MIT、MIT、PSF-2.0，包里附许可证全文 |
| `runtime-tuning` 主题里的"IMU 单独读取"做法 | JoyandAI/MicroDuck `duck-control/src/ftbus.rs`（只参考做法，代码是我们自己写的） | 2026-10-03 提交 8451c1e | Apache-2.0 |

`overlay/`、`patches/`、`scripts/`、`docs/` 是本仓库自己写的。写飞特后端时允许依据的资料列在 `docs/飞特后端设计.md` 第 2 节。

kissqy、fanhao375、jyg9 的仓库只作阅读参考，本仓库不包含它们的代码、配置或测试。
