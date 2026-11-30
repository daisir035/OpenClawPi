# smalldog 放置部署

部署目录：`/home/sunrise/OpenClawPi`，Python：该目录的 `.venv/bin/python`。
独立环境使用系统已有 NumPy/SciPy/Pillow，不更改系统 Python；机械臂 SDK、相机 SDK、模型库和碰撞库安装到 venv。
模型与姿态文件在 `assets/dog_piper/`。`DOG_PIPER_URDF`、`DOG_PIPER_POSES` 可覆盖默认位置。

USB-CAN 在这台小狗上枚举为 `can1`（gs_usb），`can0` 是板载 SPI CAN，不是本次机械臂接口。
`run_on_smalldog.sh` 默认导出 `DOG_PIPER_CAN=can1`，也允许环境变量覆盖。请勿仅依据编号接错硬件。

只预览，不连接设备：

```bash
ssh smalldog '/home/sunrise/OpenClawPi/demos/dog_piper/run_on_smalldog.sh place --empty-run'
```

在小狗终端执行空爪演示（或从笔记本使用 `ssh -t` 保留 PLACE 输入）：

```bash
ssh -t smalldog '/home/sunrise/OpenClawPi/demos/dog_piper/run_on_smalldog.sh place --empty-run --execute'
```

携物放置去掉 `--empty-run`。执行会检查实际起点、使能、夹爪反馈；重新采集深度并规划，接近松爪前要求输入 PLACE。
当前仅迁移 arm-only 放置，不读取或切换机器狗模式，不支持在这台板上运行未安装模型的 SAM3 抓取。
抓取历史几何用于同一物体/同一夹持关系和空爪虚拟包络；不同物体或重夹后不能直接复用。

USB 重连后如接口 DOWN，确认 USB-CAN 的实际接口名再启用：

```bash
sudo ip link set can1 up type can bitrate 1000000
ip -details -statistics link show can1
```

本机网页 GUI 的“重置 CAN”按钮做同样的事（经 `sudo -n` 先 down 再 up），作用于 `DOG_PIPER_CAN`，不会碰板载 `can0`。这只启用 CAN，不使能机械臂。接口 UP 不等于机械臂已在线；无关节/法兰/夹爪反馈时应检查电源、CAN 接线和终端电阻，不能跳过反馈检查。

手眼标定仍唯一来自 `skills/grab_skill/sam3/realsense-sam.py` 的 `J6_TO_CAMERA` 常量。
深度放置通过轻量变换模块读取该常量，不导入 Open3D、Torch 或 SAM3。
更改相机安装位置后须重新标定，不能沿用旧变换。

本次部署不自动启动执行，不注册开机运动服务。实机完整放置需在接口收到真实反馈后验证。

## 分离式 SAM3（新增）

板端抓取现可通过 `run_split_on_smalldog.sh` 调用本机 GPU SAM3；相机、规划和执行留在板端，放置保持纯深度。完整框架、启动隧道、仅相机诊断和执行入口见 [SPLIT_SAM3.md](SPLIT_SAM3.md)。原先“板端未安装 SAM3 所以不支持抓取”的限制针对独立板端模式；split 模式不在板端安装或运行 SAM3。
