# 网页工作台

在电脑浏览器里，经 USB 线（ADB）连上机器人：自动找到舵机串口，一键安装固件、写入 HD1910 配置并启动 robotd，还能直接在机器人上执行命令。

**直接用：https://microducker.github.io/microduck-runtime/** （Chrome / Edge，默认装最新发布的固件）

下面的 `serve.sh` 是在本机用自己刚打的包时用的。

## 发布到网页

```
tools/web-flasher/publish-pages.sh            # 把 firmware/build/dist 里最新的 HD1910 包和页面发布到 gh-pages
tools/web-flasher/publish-pages.sh a.tar.gz   # 指定要发布的包（可以多个，第一个是"最新"）
```

`gh-pages` 分支每次整个替换，不保留旧包；带 `.dirty`（有未提交改动时打的）的包不发布。

## 用法

1. USB 线连上机器人的 USB 口（ADB）。
2. 电脑上如果开着 adb，先关掉，否则 USB 被它占着：`adb kill-server`。
3. 启动页面，用 Chrome 或 Edge 打开 http://127.0.0.1:8765 ：

   ```
   ./serve.sh
   ```

   WebUSB 只在 localhost 或 https 下可用，直接双击 `index.html`（file://）不行。
4. 点"连接机器人"。连上后先做环境检查，再自动扫描舵机串口，选中找到舵机的那个；固件包默认是最新发布的 → 安装并启动。
5. 右边是机器人上的真终端（经 ADB 打开的 shell，带伪终端）：直接点进去打字，Tab 补全、方向键、Ctrl+C、vi、top 都能用。工作台的操作（安装、常用命令按钮）也是把命令敲进这个终端执行的，所以你看得到它在做什么，也能随时 Ctrl+C 中断。

## 终端怎么和工作台配合

连上后打开一个 shell，在提示符里加一段看不见的标记（OSC 777 `md-prompt`），工作台据此知道 shell 是否空闲；工作台敲的每条命令后面跟 `; /tmp/md-done <编号> $?`，用另一段看不见的标记报告退出码，安装结果就靠它判断。终端正在跑别的命令时，工作台不会插进去，会提示先等它结束或按 Ctrl+C。环境检查和串口扫描要解析结果，在后台单独执行，不占终端。

## 环境检查

页面先检查浏览器（要 https 或 localhost、支持 WebUSB），连上后推送 `check.sh` 到机器人上只读地检查：root 或免密 sudo、aarch64、systemd、glibc ≥ 2.31、tar/sha256sum 等工具、python3、`/tmp` 和 `/opt` 的空间、有没有官方安装或官方更新程序、模型集是不是本工具装的、robotd 状态、系统时间。有不通过（✗）的项时不能安装；"!" 表示能装但要留意。

## 写入 HD1910 实机参数

勾选时，安装后运行包里的 `apply-hd1910-profile.sh`：备份 robotd 配置，写入实机调好的设置（舵机 P5/D0、翻滚时 P6、腿/头平滑 0.7/0.5、电压补偿、站立动作 ×0.7 防抖、摔倒由站立模型起身、坐下用新坐站模型而站起用旧模型），重启 robotd 并逐项核对，打印 OK 或哪项不对。不勾就只装程序和模型，配置保持原样。

"装完启用模型"：第一次装的机器人配置里 `[policy] enabled = false`（先查总线用），这时模型装好了但不会驱动机器人。勾上它（需要同时勾"写入 HD1910 实机参数"）会运行 `apply-hd1910-profile.sh --enable-policies` 把它打开；终端里也有"启用模型"按钮。

## 串口怎么找

推送 `probe.py` 到机器人上运行：列出有硬件的串口，去掉内核控制台（调试串口），被别的进程占着的只报告不打开（robotd 正在用的就是当前能用的那个）；其余的在 1 Mbaud 下对 MicroDuck 的每个舵机 ID 和总线 IMU（200）各发一次飞特 PING，只问不写任何寄存器。找到回应最多的那个默认选中，也可以手动填写。

装固件时，如果机器人上已经有配置、而选的串口和配置里不同，会先备份再把 `[bus] port` 改成选的串口。

## 手柄

装机时一起装好，不用单独选：

- **官方手柄**（Xbox、DualSense、Switch 式 Pro 手柄）：`padd`（上游的手柄程序）直接读。第一次让手柄进配对模式，点终端上方的"配对官方手柄"（即机器人上的 `pad-pair`），以后开机自己连。
- **CodexPad-S10**：`s10-pad` 服务用 BLE 连它，再在系统里模拟成一个标准手柄交给 `padd`。第一次在 S10 上按住 **Start + ✕** 直到蓝灯常亮，之后开机就自动连；点"配对 S10"会等 30 秒并告诉你连上没有。"S10 按键测试"能看到它发来的原始数值。

两种手柄的按键一样（S10 的 ✕○□△ 对应 A B X Y）：Start 起立/开关模型，✕ 坐下↔站起，D-pad 切换摇杆的用途（左：走路，上：转头，右：走路+转头，下：身体姿态），左摇杆走，右摇杆转向或看。手柄断开时机器人会坐下。

## 手机

`duck-ble` 服务让手机 App 通过蓝牙连机器人：遥控（摇杆帧走和手柄一样的路）、做动作、开关模型、看电量、配 Wi-Fi。协议见 [docs/蓝牙协议.md](../../docs/蓝牙协议.md)。

- 手机上搜 `MicroDuck-XXXX`，第一次连接要配对。新手机只能在机器人开机后 5 分钟内，或点"开放手机配对"后 5 分钟内配对；配过的手机随时能连。
- "手机蓝牙"显示服务状态、机器人的蓝牙名、已配对的设备和最近日志。
- 配 Wi-Fi 要机器人上有 NetworkManager，环境检查里"配网"一项会提示。
- 机器人同时只认一个手柄：用手机遥控时关掉 S10。

## 固件包从哪来

`serve.sh` 启动时读 `firmware/build/dist/`（`firmware/scripts/package.sh` 的输出），按打包时间排序，最新的排第一并默认选中，下拉框里还能选最近 10 个；页面安装时下载它并核对 SHA-256。打了新包后重新运行 `serve.sh` 就能看到。别的目录用 `DIST=<目录> ./serve.sh`；也可以在页面上"从电脑选其他文件"。

网页版读的是 Pages 上的 `releases.json` 和 `releases/`，由 `publish-pages.sh` 生成，格式和 `serve.sh` 的一样。没用 GitHub Release 附件，是因为浏览器不能跨域下载它。

## 它在机器人上做什么

推送固件包 `microduck-pkg.tar.gz` 和 `flash.sh` 到 `/tmp`，然后执行 `flash.sh`：

1. 用 SHA-256 核对推上去的包和电脑上选的一致；
2. 解压，运行包里的 `install-on-robot.sh --port <舵机串口>`，已有配置时把串口写进去；
3. 勾选了"写入 HD1910 实机参数"时运行 `apply-hd1910-profile.sh`（见上）；
4. 重启 robotd，确认它在运行。

ADB 不是 root 时用 `sudo -n`。每一步的输出都显示在页面上，任何一步失败就停下并给出退出码。

## 文件

| 文件 | 作用 |
|---|---|
| `index.html` | 页面和全部流程 |
| `flash.sh` | 推到机器人上执行的安装脚本 |
| `probe.py` | 推到机器人上执行的串口探测（需要机器人上有 python3） |
| `check.sh` | 推到机器人上执行的环境检查（只读） |
| `vendor/adb.bundle.js` | ADB 库（[ya-webadb](https://github.com/yume-chan/ya-webadb) 的 `@yume-chan/adb` 等，MIT），打包好的，页面不需要联网 |
| `vendor/term.bundle.js`、`vendor/xterm.css` | 终端（[xterm.js](https://github.com/xtermjs/xterm.js) 6.0.0 和 fit 插件，MIT） |
| `src/`、`package.json` | 重新生成 `vendor/`：`npm install && npm run build` |
| `serve.sh` | 生成 `releases.json`、链接固件目录，本机起一个 http 服务 |
| `publish-pages.sh` | 把页面和固件包发布到 GitHub Pages |

## 状态

- 页面、ADB 库加载已在浏览器里检查过，串口探测在 Linux 上用虚拟串口测过；**还没有接真机用过**。
- 待补：机器人上 adbd 是否需要授权、是否以 root 运行；推送大包的速度；装完后自动跑一遍 `apply-hd1910-profile.sh --check` 以外的检查。
