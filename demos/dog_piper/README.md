# 载臂狗两侧观察动作 demo

本地浏览器里的 URDF 运动学动画，不连接 CAN、相机或实机。

## 完整抓取放置仿真（MuJoCo）

先运行离线技能轨迹和接触检查，再在 MuJoCo 中重新计算带自由机身、重力、夹爪、物体和桌面的动力学：

```bash
demos/dog_piper/.venv/bin/python demos/dog_piper/full_chain.py --output demos/dog_piper/runs/raise_first_bullet
demos/dog_piper/.venv/bin/python demos/dog_piper/mujoco_chain.py \
  --source demos/dog_piper/runs/raise_first_bullet \
  --output demos/dog_piper/runs/raise_first_mujoco
demos/dog_piper/.venv/bin/python demos/dog_piper/replay_chain.py \
  --run demos/dog_piper/runs/raise_first_mujoco --port 8097
```

打开 http://127.0.0.1:8097 播放 MuJoCo 实际关节与物体轨迹。两阶段的 `report.json` 和 `trajectory.npz` 分别保存在对应的 `runs` 目录。流程为：机械臂六轴 0 位→机器狗受控趴下并进入阻尼→保持 J1=0° 先抬臂→J1 转向抓取侧 −90°→抓取并确认双指接触→携物回抓取观察位→回零→携物起身→保持 J1=0° 先抬臂→J1 转向放置侧 +90°→桌面分析→桌上方约 10 cm 松爪→回放置观察位→回零→检查桌面落稳。相机与深度图由场景已知物体位姿、桌面点云替代。MuJoCo 复用第一阶段技能轨迹；由于两引擎阻尼趴卧后的机身落点不同，抓取接近段会根据 MuJoCo 实际机身位姿重新求解末端目标。在双指接触后启用仿真抓取约束、松爪时解除；落桌和离爪由物理引擎计算。纯摩擦夹持曾失败，不能把约束演示当作夹持力验证。没有运行视觉或真实驱动。摩擦、执行器增益未标定，仿真通过不能直接用于实机。

## 启动

在仓库根目录执行（Python 3.10+）：

```bash
uv venv demos/dog_piper/.venv --python python3
uv pip install --python demos/dog_piper/.venv/bin/python -r demos/dog_piper/requirements.txt
demos/dog_piper/.venv/bin/python demos/dog_piper/demo.py
```

已创建环境时只需最后一行。打开 http://127.0.0.1:8093 ，点击“从头播放”。拖动场景旋转视角，滚轮缩放；可暂停、调节进度、切换速度及俯视/正面视角。动画结束保持终点，不自动回摆。默认暂停，方便先查看模型。

可覆盖数据源与端口：

```bash
demos/dog_piper/.venv/bin/python demos/dog_piper/demo.py \
  --urdf /home/dell/Downloads/狗臂/urdf/dog_piper.urdf \
  --poses /home/dell/Github/rl_sar/policy/0315/base.yaml --port 8093
```

URDF 和相对引用的 meshes 目录必须一起保留。源模型不复制、不修改；floating 根关节仅在加载的内存副本中设为 fixed，由查看器根据网格最低点移动根节点。

## 22 秒观察姿势预览

| 时间 | 动作 |
|---|---|
| 0–2 s | 机械臂六轴 0 位，狗为趴卧参考几何 |
| 2–4 s | 保持 J1=0°，先抬臂到抓取观察的 J2–J6 |
| 4–6 s | J1 顺时针转到 −90° |
| 6–8 s | 停留在抓取观察姿势 |
| 8–10 s | 机械臂回零 |
| 10–14 s | 狗退出阻尼、受控起身；机械臂保持零位 |
| 14–16 s | 保持 J1=0°，先抬臂到放置观察的 J2–J6 |
| 16–18 s | J1 逆时针转到 +90° |
| 18–20 s | 停留在放置观察姿势 |
| 20–22 s | 机械臂回零 |

俯视时顺时针为负。模型安装 yaw=180°；当前演示姿势下，抓取法兰位于狗身 +Y 侧，放置法兰位于 -Y 侧。

狗姿势按 YAML 的 `joint_names` 映射 `lie_down_pos` 和 `default_dof_pos`。机械臂观察姿势读取 `skills/dog_arm/observation_poses.json`，与两个 skill 共享。抓取 J2–J6 从原始 grab_skill 法兰位姿求解（约 `[62.22,-62.39,-0.80,58.92,1.79]` 度），J1 改为 −90°；放置保持 `[90,60,-60,0,30,0]` 度候选。夹爪演示参数固定 0.04 m，不用于携物动作。关节解经过模型 FK 核对，尚非实机验证结果。根节点贴地只是几何展示，不是接触动力学；两侧标记不是可达空间计算。这个预览没有模拟识别、抓取物体、释放、碰撞规划或稳定性验证；完整物理流程见上方 MuJoCo 回放。

## 检查

```bash
demos/dog_piper/.venv/bin/python demos/dog_piper/demo.py --check
demos/dog_piper/.venv/bin/python -m unittest discover -s demos/dog_piper -p 'test_*.py' -v
```

`--check` 检查资源、关节名称、221 个时间采样点的限位与有限几何高度、关键阶段角度和法兰两侧终点；失败会退出并报告。检查通过不是实机安全证明。

抓取阶段标注狗 Passive 阻尼（Kp=0，Kd 从 --poses 的 passive_kd 读取）。URDF 查看器不做动力学；趴下仍是 lie_down_pos 参考几何，不能代表阻尼后实际沉降形态。真实流程要求先趴下有支撑，再进入阻尼，确认稳定后观察。
