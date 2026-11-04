# grab_skill部署

## 依赖

1. SAM3分割模型:[https://github.com/facebookresearch/sam3](https://github.com/facebookresearch/sam3)
2. pyAgxArm机械臂驱动:[https://github.com/agilexrobotics/pyAgxArm](https://github.com/agilexrobotics/pyAgxArm)
3. realsense-ros驱动:[https://github.com/realsenseai/realsense-ros](https://github.com/realsenseai/realsense-ros)
4. 手眼标定:[https://github.com/agilexrobotics/Agilex-College/tree/master/piper/handeye](https://github.com/agilexrobotics/Agilex-College/tree/master/piper/handeye)

## 部署

```bash
conda create -n fastsam python=3.12
conda deactivate
conda activate fastsam

pip install torch==2.7.0 torchvision torchaudio --index-url https://download.pytorch.org/whl/cu126  #改成适配你显卡和显卡驱动的版本

cd sam3
pip install -e .

# 修改 realsense-sam.py 中 J6_TO_CAMERA 为实际法兰到彩色光学系标定参数

# 自动流程（需要已验证的观察位姿及硬件）
python realsense-sam.py --prompt "red cube" --auto

# 人工调试界面
python realsense-sam.py

# A=主臂零力  D=普通模式+记录位姿  S=回零  X=复现位姿  Q=夹爪开  E=夹爪合  p=点云/抓取  t=改提示词  g=下发抓取  Esc=退出
```

## 如何使用

```bash
user>    请学习一个新技能：在目录下“your_openclaw_path/skills/grab_skill”

openclaw>   .......(“已经学会了”)

user>   进行测试，现在抓取桌面上的萝卜

openclaw>   .......(“成功抓取”)

```
自动流程无需图形显示。退出码为 0 只表示动作流程完成，不代表物体保持检测通过。支持 pyrealsense2 直连；ROS2 模式下已有相机节点时使用 `--no-camera-launch`。详细限制与离线测试见 `skills/grab_skill/SKILL.md`。
