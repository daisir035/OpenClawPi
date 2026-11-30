# smalldog 硬件端 + 本机 SAM3

```mermaid
flowchart LR
  subgraph edge[smalldog]
    camera[D435i USB3] --> snapshot[同步 RGB-D + 机械臂反馈]
    snapshot --> obs[observation.npz]
    executor[板端校验 / 动作与夹持检查] --> can[can1 / PiPER]
  end
  subgraph pc[本机]
    worker[8603 SAM3 / RTX 4090]
    planner[8604 规划服务：几何 + 逆解 + 碰撞检查，模型常驻]
  end
  snapshot -->|单帧 PNG| worker
  worker -->|packed mask| obs
  obs -->|单次观测| planner
  planner -->|关节目标 JSON| executor
```

smalldog 负责硬件闭环，网络只参与机械臂静止观察时的单次分割和单次规划。没有通过 Wi-Fi 持续发送关节控制，也不传连续 RGB-D 视频。规划服务只接收观测、只返回关节目标，本身不接触相机或 CAN；板端核对返回计划属于本次观测后才执行。两台机器的时钟不要求同步，观测年龄由板端计算后传给规划服务。

本机网页 GUI：运行 `run_split_from_pc.sh gui smalldog` 后打开 <http://127.0.0.1:8610/>，可下发识别、预览和经过现场确认的实机任务，回传图像、阶段、日志与错误。启动方式和操作边界见 [本机控制台说明](LOCAL_CONSOLE.md)。

## 启动（本机）

使用网页 GUI 时只需启动 GUI 并点“启动 SAM3 服务”，隧道由 GUI 的 SSH 长连接提供，见 [本机控制台说明](LOCAL_CONSOLE.md)。以下命令用于不经过 GUI 的命令行流程。

前提是 `ssh smalldog` 可通过已配置的密钥登录；框架不保存密码。以下两个命令各占一个终端，保持运行：

```bash
/home/dell/Github/OpenClawPi/demos/dog_piper/run_split_from_pc.sh serve
/home/dell/Github/OpenClawPi/demos/dog_piper/run_split_from_pc.sh tunnel smalldog
```

第一个命令在本机加载 SAM3 和规划服务，第二个通过 SSH 把 **smalldog 的 127.0.0.1:8603、8604** 转发到本机同名端口。服务仅监听回环地址，不开放局域网 HTTP 端口。SSH 每 5 秒检查连接，连续 3 次无响应则退出；转发端口已占用时立即失败，不能静默连到其他服务。

首次部署或代码更新：

```bash
/home/dell/Github/OpenClawPi/demos/dog_piper/run_split_from_pc.sh deploy smalldog
/home/dell/Github/OpenClawPi/demos/dog_piper/run_split_from_pc.sh check smalldog
```

部署只同步指定代码文件，不删除远端内容，不覆盖相机标定源、观察姿势、模型资产或历史 runs。被替换的文件保留 带时间戳的 `.before-split-*` 副本。远端沿用 `/home/sunrise/OpenClawPi/.venv`，其中已预装 NumPy/SciPy/Pillow、RealSense、机械臂 SDK、yourdfpy 和 PyBullet；不用安装 Torch 或 SAM3。`DOG_PIPER_GPU_PYTHON` 可覆盖本机 fastsam 解释器。SSH 主机参数也可换成已配置的别名或 `sunrise@IP`。

## 当前只有相机：先验证只读链路

相机接 smalldog 的 USB3 数据口并供电后，从本机执行：

```bash
ssh smalldog '/home/sunrise/OpenClawPi/demos/dog_piper/run_split_on_smalldog.sh camera --object "red cube" --output /home/sunrise/OpenClawPi/demos/dog_piper/runs/camera_check/observation.npz'
```

这个入口只采集同步 RGB-D 和执行本机 SAM3 分割，不连接 CAN，不使能/移动机械臂，也不要求机械臂反馈。保存 RGB PNG、mask PNG 和含原始深度的 NPZ；产物标记 `source=camera_only_sam3_diagnostic`、`motion_ready=false`，没有基座变换和关节姿态，不能用于执行抓取。

目标不在视野、多个同名目标或置信度不足会失败；可先用相机 SDK 枚举确认设备存在。仅 USB Hub 被枚举不代表相机在线。用已保存 RGB 做 `segment` 验证只能证明软件/网络链路，不能代替现场相机验证。

## 接入机械臂后的入口

USB-CAN 接到 smalldog 后确认实际接口，当前部署默认 `DOG_PIPER_CAN=can1`；板载 can0 不作为机械臂接口。以下命令只预览，不连接设备：

```bash
ssh smalldog '/home/sunrise/OpenClawPi/demos/dog_piper/run_split_on_smalldog.sh grab --object "red cube"'
ssh smalldog '/home/sunrise/OpenClawPi/demos/dog_piper/run_split_on_smalldog.sh place'
```

现场确认姿态、标定、支撑和运动范围后，明确增加 `--execute` 才操作硬件；放置需要 `ssh -t` 保留 PLACE 确认：

```bash
ssh -t smalldog '/home/sunrise/OpenClawPi/demos/dog_piper/run_split_on_smalldog.sh grab --object "red cube" --execute'
ssh -t smalldog '/home/sunrise/OpenClawPi/demos/dog_piper/run_split_on_smalldog.sh place --execute'
```

抓取开始前先检查识别服务，服务不可用时不开始观察位运动；正式采集前再次检查。网络识别失败时保持在观察位，不自动重试动作、不使用上次掩码、不回退到板端 CPU 推理。现有夹持反馈、观察位校验、抓取观测 30 秒窗口、放置确认和路径检查继续生效。相机或臂安装变化须重新确认标定；此框架没有新增整机碰撞或落稳检测。

未配置 `DOG_PIPER_SAM3_URL` 时原本机流程继续使用本机 Unix worker；split wrapper 配置该环境变量选择远端 SAM3。规划同理：split wrapper 设置 `DOG_PIPER_PLAN_URL`（默认 `http://127.0.0.1:8604`），未设置时才在本地子进程规划，此时 `DOG_PIPER_PLANNER_PYTHON` 选择解释器。配置了 URL 而规划服务不可达时，在动作前报错，不静默回退到板端。

## 效率和故障边界

- 只上传 640×480 单帧无损 PNG，示例约 254–279 KB；二值 mask 打包后 38.4 KB，JSON base64 在线约 51.2 KB。深度和标定不上传。
- Frame ID、名称、图像尺寸、mask 长度、置信度和请求时长均校验。时间新鲜度用板端自身时钟，不依赖两台机器时钟同步。
- 就绪检查上限 90 秒（允许首次模型加载）；识别请求 10 秒，HTTP 输入 2 MiB、图像上限 1280×720 像素、响应 256 KiB。超时或无目标均拒绝本轮结果。
- 本机 SAM3 worker 复用已有模型，空闲 10 分钟释放；HTTP 服务自身不因空闲退出，下次 ready 可重新加载。
- 停止：在 serve / tunnel 终端按 Ctrl-C。需要立即释放模型时，用 fastsam 解释器运行 `arm_only_sam3.py stop`；不要在其他本机任务仍用同一模型时停止它。

2026-11-03 实测：smalldog ARM64 客户端 → 实际 Wi-Fi/SSH 隧道 → 本机 RTX 4090 → 返回，4 次保存图像请求总耗时 0.319–0.444 秒（含板端 PNG 编码），两张图输出 mask 均与各自原始保存结果逐像素一致。板端没有导入 Torch。结果见 `runs/split_sam3_20261103/edge_benchmark.json`。这是实际跨机器软件链路测量，尚不包含新相机帧采集、规划或实机动作。

## 本次现场验证结果

相机重新插接后，smalldog 枚举到 D435i，USB 3.2。`camera --object "red cube"` 成功采集新 RGB-D，同步时间差 0.018 ms；本机返回置信度 0.8253、5476 像素 mask。板端 PNG 编码+网络+本机识别总计 0.438 秒，其中服务器识别 0.224 秒。将同一新图直接送本机 worker，mask 与分数均与跨机器返回完全一致。源图、掩码、原始 RGB-D 与报告位于 `runs/split_sam3_20261103/live_red_cube*` 和 `live_camera_report.json`。

该相机诊断没有打开 CAN。现场 `can1` 尚未出现，机械臂未接入；不能把此结果当作抓取、放置或整机安全验证。当前服务和隧道已经启动，没有配置开机自启。隧道不承担运动期控制，断开隧道不等于急停；识别失败会在本轮后续规划/执行之前中止。

最终本机 demo/流程测试 50 项、原抓取 23 项、桌面估计 10 项（共 83 项）通过；smalldog 上独立传输/诊断测试 7 项通过，模型检查 PASS。没有进行机械臂使能、回零、夹爪或运动操作。
