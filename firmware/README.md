# MicroDuck 飞特版固件

本目录下的命令都在 `firmware/` 里运行（`scripts/...` 指 `firmware/scripts/...`）。

官方运行时 [pollen-robotics/microduck](https://github.com/pollen-robotics/microduck) 加上我们的飞特 HD1910 改动。
**不 fork 官方仓**：官方代码是 `upstream/` 子模块，原样不动；我们的改动单独放，构建时套上去。

```
upstream/               官方仓（子模块）。它的 HEAD 就是"当前跟到官方哪一版"
overlay/<主题>/          我们新增的文件，按它在官方树里的路径存放
patches/<主题>.patch     我们对官方已有文件的修改
patches/series          套用哪些主题、按什么顺序
build/src               临时工作树：官方 + 全部主题，每个主题一个提交（不入库）
scripts/                下面这些命令
```

## 日常用法

| 要做的事 | 命令 |
|---|---|
| 第一次拉下来 | 在仓库根目录 `git submodule update --init` |
| 生成可构建的源码 | `scripts/apply.sh` |
| 本机测试 | `scripts/build.sh test` |
| 给机器人出二进制（aarch64） | `scripts/build.sh board` |
| 打成安装包（见 `docs/板端部署.md`） | `scripts/package.sh` |
| 看官方有没有更新、我们的改动还套不套得上 | `scripts/check-upstream.sh` |
| 跟到官方最新 | `scripts/bump.sh` |

`build.sh` 需要 Rust（`cargo`）；`board` 还需要 `zig` 和 `cargo-zigbuild`，与官方 `.cargo/config.toml` 的要求一致。

## 改我们自己的代码

在 `build/src` 里改（它是个正常的 git 工作树），提交时标题写 `topic: <主题名>`，然后：

```
scripts/save.sh        # 把 build/src 里的提交写回 overlay/ 和 patches/
```

新主题就是一个新标题的提交；同一主题的提交要挨在一起。

## 跟官方升级、解决冲突

```
scripts/check-upstream.sh     # 只看不改：列出官方动了哪些我们也改过的文件，试套一遍
scripts/bump.sh               # 套到官方最新 → 测试 → 重新定版
```

套不上时 `bump.sh` 会停下并列出冲突文件，这时：

1. 在 `build/src` 里改掉 `<<<<<<<` 标记，`git -C build/src add <文件>`
2. `scripts/continue.sh` —— 提交这个主题，继续套后面的
3. `scripts/build.sh test`
4. `scripts/accept.sh` —— 子模块定到新版本，补丁按新版本重写（之后再套就没有冲突了）

最后在本仓库 `git commit`：一次提交里同时包含子模块指针和重写后的补丁，所以任何一个历史提交都能原样重建。

## 现有主题

| 主题 | 内容 | 状态 |
|---|---|---|
| `feetech-bus` | 飞特 HD1910 总线后端，`[bus] servo = "feetech"` 时启用；默认仍是官方 Dynamixel 后端 | 已上实机 |
| `measure` | 实机测量：每拍记录、单关节阶跃和正弦（`docs/实机测量.md`） | 已上实机 |
| `runtime-tuning` | HD1910 实机调出来的运行端开关：站立模型只管起身、翻滚 P 提升、技能不走低通、单独的起身网络 `sitstand_rise` 等 | 已上实机，`sitstand_rise` 待测 |

## 文档

| 文档 | 内容 |
|---|---|
| `docs/上机交接.md` | 换到连鸭子的电脑上部署前先读：带什么、填什么、哪些没验证过 |
| `docs/上机测试清单.md` | 第一次上机按这个走 |
| `docs/实机测量.md` | 测量版：每拍记录、单关节阶跃和正弦，给训练侧校准仿真用 |
| `docs/策略与上机配置.md` | 运行时与训练的逐项核对、配置取值、不用手柄的操作命令 |
| `docs/仿真预演.md` | `robotd` 在 MuJoCo 里驱动我们的模型和策略；`scripts/rehearse.sh` |
| `docs/板端部署.md` | 部署包、各守护进程对板子的要求、关闭官方更新 |
| `docs/总线时序测试.md` | `feetech-bench` 的用法和判定标准 |
| `docs/飞特后端设计.md` | 后端设计、未实测项、模拟总线测试的结论 |

来源和许可见 `NOTICE.md`。
