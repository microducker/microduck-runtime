# MicroDuck 飞特版控制软件

官方运行时 [pollen-robotics/microduck](https://github.com/pollen-robotics/microduck) 加上我们的飞特 HD1910 改动，以及配套工具。

```
firmware/                 固件：官方代码 + 我们的改动，构建、打包都在这里
  upstream/               官方仓（子模块，原样不动）
  overlay/  patches/      我们的改动（新增文件 / 对官方文件的修改），构建时套上去
  policies/               模型清单（模型文件在训练仓库里导出）
  package/                装到机器人上的脚本（安装、一键配置、录制）
  scripts/                构建、打包、仿真预演命令
  docs/                   部署、测试、设计文档
  build/                  构建产物（不入库）
tools/
  web-flasher/            网页工作台：浏览器经 USB（ADB）连上机器人，找舵机串口、装固件、执行命令
```

- 固件怎么构建、怎么改、怎么跟官方升级：[firmware/README.md](firmware/README.md)
- 网页工作台：**https://microducker.github.io/microduck-runtime/** ，说明见 [tools/web-flasher/README.md](tools/web-flasher/README.md)

第一次拉下来：

```
git submodule update --init
```

来源和许可见 `NOTICE.md`。
