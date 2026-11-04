# OpenClawPi 环境安装指南

> 适用于 Ubuntu 22.04 + ROS2 Humble + NVIDIA GPU 环境

## 前置要求

| 组件 | 版本要求 | 说明 |
|------|---------|------|
| Ubuntu | 22.04 LTS | ROS2 Humble 官方支持 |
| NVIDIA 驱动 | >= 525 | `nvidia-smi` 验证 |
| ROS2 | Humble | 通过 apt 安装 |
| Miniforge3 | 最新 | 提供 conda 包管理 |
| Intel RealSense SDK | 2.x | `sudo apt install librealsense2-*` |
| uv | 最新 | `pip install uv` 加速包安装 |
| proxychains | 4.x | 代理加速下载（可选） |

---

## 1. 安装系统依赖

### 1.1 ROS2 Humble

```bash
sudo apt update && sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update && sudo apt install -y ros-humble-desktop
```

### 1.2 RealSense ROS2 驱动

```bash
sudo apt install -y ros-humble-realsense2-camera
```

### 1.3 Miniforge3

```bash
curl -L -O "https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-$(uname)-$(uname -m).bash"
bash Miniforge3-$(uname)-$(uname -m).bash
```

### 1.4 uv（Python 包加速器）

```bash
conda activate base
pip install uv
```

---

## 2. 创建 Conda 环境

### 2.1 grab_skill 环境（fastsam）

> **关键**：必须使用 Python 3.10 以兼容 ROS2 Humble 的 rclpy C 扩展

```bash
conda create -n fastsam python=3.10 -y
```

### 2.2 vl_vision_skill 环境（nerosdk）

```bash
conda create -n nerosdk python=3.10 -y
```

### 2.3 voice_skill 环境（cosyvoice）

```bash
conda create -n cosyvoice python=3.10 -y
```

---

## 3. 配置 fastsam 环境（grab_skill）

### 3.1 注入 ROS2 Python 路径

创建激活脚本，让 conda activate 时自动加载 ROS2：

```bash
mkdir -p ~/miniforge3/envs/fastsam/etc/conda/activate.d
mkdir -p ~/miniforge3/envs/fastsam/etc/conda/deactivate.d
```

写入 `~/miniforge3/envs/fastsam/etc/conda/activate.d/ros2_setup.sh`：

```bash
#!/bin/bash
ROS_SETUP="/opt/ros/humble/setup.bash"
if [ -f "$ROS_SETUP" ]; then
    source "$ROS_SETUP"
    export PYTHONPATH="/opt/ros/humble/lib/python3.10/site-packages:/opt/ros/humble/local/lib/python3.10/dist-packages:${PYTHONPATH}"
    export LD_LIBRARY_PATH="/opt/ros/humble/lib:${LD_LIBRARY_PATH}"
    export AMENT_PREFIX_PATH="/opt/ros/humble:${AMENT_PREFIX_PATH}"
    export CMAKE_PREFIX_PATH="/opt/ros/humble:${CMAKE_PREFIX_PATH}"
fi
PIPER_SETUP="$HOME/piper_ros/install/setup.bash"
if [ -f "$PIPER_SETUP" ]; then
    source "$PIPER_SETUP"
fi
```

### 3.2 安装 PyTorch

```bash
conda activate fastsam
proxychains uv pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu126
```

> 根据你的 CUDA 版本选择 index-url：
> - CUDA 12.6: `cu126`
> - CUDA 12.1: `cu121`
> - CUDA 11.8: `cu118`

### 3.3 安装 SAM3 及 grab_skill 全部依赖

```bash
proxychains uv pip install \
    "numpy>=1.26,<2" \
    timm \
    tqdm \
    "ftfy==6.1.1" \
    regex \
    "iopath>=0.1.10" \
    typing_extensions \
    huggingface_hub \
    "setuptools<71" \
    einops \
    opencv-python \
    pyrealsense2 \
    Pillow \
    scikit-image \
    scikit-learn \
    scipy \
    pycocotools \
    numba \
    matplotlib \
    decord \
    psutil \
    open3d
```

### 3.4 Editable 安装 SAM3 包

```bash
proxychains uv pip install -e /path/to/OpenClawPi/skills/grab_skill/sam3
```

### 3.5 验证 fastsam 环境

```bash
conda activate fastsam
python -c "
import torch; print(f'torch {torch.__version__}, CUDA: {torch.cuda.is_available()}')
import sam3; print('sam3 OK')
import cv2; print(f'opencv {cv2.__version__}')
import rclpy; print(f'rclpy OK')
from sensor_msgs.msg import Image; print('sensor_msgs OK')
from cv_bridge import CvBridge; print('cv_bridge OK')
from geometry_msgs.msg import PoseStamped; print('geometry_msgs OK')
from tf2_ros import TransformBroadcaster; print('tf2_ros OK')
import pyrealsense2 as rs; print('pyrealsense2 OK')
import open3d as o3d; print(f'open3d {o3d.__version__}')
print('=== ALL CHECKS PASSED ===')
"
```

---

## 4. 配置 nerosdk 环境（vl_vision_skill）

```bash
conda activate nerosdk
proxychains uv pip install pyrealsense2 opencv-python ollama numpy
```

---

## 5. 配置 cosyvoice 环境（voice_skill）

### 5.1 安装 PyTorch

```bash
conda activate cosyvoice
proxychains uv pip install torch torchaudio --index-url https://download.pytorch.org/whl/cu121
```

### 5.2 安装 CosyVoice 依赖

```bash
proxychains uv pip install \
    "conformer==0.3.2" \
    "deepspeed==0.15.1" \
    "diffusers==0.29.0" \
    "fastapi==0.115.6" \
    "gdown==5.1.0" \
    "gradio==5.4.0" \
    "grpcio==1.57.0" \
    "grpcio-tools==1.57.0" \
    "hydra-core==1.3.2" \
    "HyperPyYAML==1.2.3" \
    "inflect==7.3.1" \
    "librosa==0.10.2" \
    "lightning==2.2.4" \
    "matplotlib==3.7.5" \
    "modelscope==1.20.0" \
    "networkx==3.1" \
    "numpy==1.26.4" \
    "omegaconf==2.3.0" \
    "onnx==1.16.0" \
    "onnxruntime-gpu==1.18.0" \
    "protobuf==4.25" \
    "pydantic==2.7.0" \
    "pyworld==0.3.4" \
    "rich==13.7.1" \
    "soundfile==0.12.1" \
    "tensorboard" \
    "transformers==4.51.3" \
    "x-transformers==2.11.24" \
    "uvicorn==0.30.0" \
    "wetext==0.0.4" \
    "wget==3.2" \
    simpleaudio \
    phonemizer \
    einops \
    cython
```

---

## 6. 下载 SAM3 模型权重

```bash
mkdir -p ~/.cache/modelscope/hub/models/facebook/sam3/
```

从以下任一地址下载 `sam3.pt`（约 3.3GB）：
- ModelScope: https://www.modelscope.cn/models/facebook/sam3
- HuggingFace: https://huggingface.co/facebook/sam3

放到：`~/.cache/modelscope/hub/models/facebook/sam3/sam3.pt`

---

## 7. 运行测试

### 7.1 SAM3 推理测试

```bash
conda activate fastsam
python -c "
import torch
from sam3.model_builder import build_sam3_image_model
from sam3.model.sam3_image_processor import Sam3Processor
from PIL import Image

device = 'cuda' if torch.cuda.is_available() else 'cpu'
model = build_sam3_image_model(device=device, checkpoint_path='$HOME/.cache/modelscope/hub/models/facebook/sam3/sam3.pt')
processor = Sam3Processor(model, device=device)

image = Image.open('任意图片路径.jpg')
state = processor.set_image(image)
output = processor.set_text_prompt(state=state, prompt='目标物体英文名')
masks, boxes, scores = output['masks'], output['boxes'], output['scores']
print(f'检测到 {len(masks)} 个对象')
"
```

### 7.2 grab_skill 实时运行（摄像头 + ROS2）

```bash
conda activate fastsam
python /path/to/OpenClawPi/skills/grab_skill/sam3/realsense-sam.py --prompt "bottle"
```

> 按 `t` 键实时修改提示词，`p` 计算点云，`g` 下发抓取，`Esc` 退出。

---

## 8. 常见问题

### Q: `rclpy` 导入报 `_rclpy_pybind11` 找不到
**原因**：Python 版本不匹配。ROS2 Humble 的 rclpy 是为 Python 3.10 编译的。
**解决**：确保 fastsam 环境是 `python=3.10`，不要用 3.11/3.12/3.13。

### Q: `conda activate fastsam` 后 `import rclpy` 失败
**原因**：ROS2 Python 路径未注入。
**解决**：检查 `~/miniforge3/envs/fastsam/etc/conda/activate.d/ros2_setup.sh` 是否存在且正确。

### Q: `pkg_resources is deprecated` 警告
**原因**：setuptools 版本过高。
**解决**：`uv pip install "setuptools<71"`

### Q: 摄像头画面出不来 / ROS2 话题无数据
**原因**：RealSense ROS2 驱动未启动。
**解决**：另开终端运行：
```bash
source /opt/ros/humble/setup.bash
ros2 launch realsense2_camera rs_launch.py
```

### Q: CUDA out of memory
**原因**：SAM3 模型较大（840M 参数）。
**解决**：使用 `--device cpu` 或减小输入分辨率。
