import argparse
import json
import multiprocessing as mp
import os
import queue
import signal
import subprocess
import tempfile
import sys
import time

import cv2
import numpy as np

# ROS2 TF & 图像（可选：未安装 ROS2 时仅跳过 TF/相机）
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import TransformStamped, PoseStamped
    from tf2_ros import TransformBroadcaster
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
    from std_msgs.msg import Header
    from visualization_msgs.msg import Marker, MarkerArray
    from builtin_interfaces.msg import Duration as BuiltinDuration
    from cv_bridge import CvBridge

    _ROS_AVAILABLE = True
except ImportError:
    _ROS_AVAILABLE = False
    rclpy = None
    Node = None
    TransformStamped = None
    TransformBroadcaster = None
    Image = None
    CameraInfo = None
    CvBridge = None
import open3d as o3d
import pyrealsense2 as rs
import torch
from PIL import Image as PILImage

# ------------------- 机械臂相关配置（与 heihei.py 一致）-------------------
ROBOT_TYPE = "piper"
CAN_CHANNEL = "can0"
TCP_OFFSET = [0.0, 0.0, 0.1358, 0.0, 0.0, 0.0]  # TCP Z 轴 +13.58cm
SPEED_PERCENT = 30
MOTION_TIMEOUT = 15.0
POSE_SAVE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "recorded_j6_pose.json")  # J6 法兰位姿保存路径（与 heihei 共用）
# 狗背两侧共享观察配置（grab.joint_degrees），--observation shared 时使用
OBSERVATION_PROFILE_FILE = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "dog_arm", "observation_poses.json")
GRIPPER_MAX_WIDTH = 0.1  # 夹爪最大开口 (m)
GRIPPER_MIN_WIDTH = 0.0  # 夹爪最小开口 (m)
GRIPPER_FORCE = 2.0  # 夹爪夹持力 (N)

# 使用 RealSense ROS2 驱动时，深度图单位通常为毫米（uint16）
DEPTH_SCALE_ROS = 0.001  # 每个深度单位对应的米数（mm -> m）

# J6 到相机坐标系的变换 [x, y, z, qx, qy, qz, qw]（与 j6_pose_tf_node.py 一致）
# 即 T_j6_to_camera，用于 T_result = T_j6 @ T_j6_to_camera（相机在基座系下）
# 手眼标定结果更新于 2026-10-30
J6_TO_CAMERA = [
    -0.07275644127258876,   # x
    0.03791068622426816,    # y
    0.0627231221664346,     # z
    -0.13811465529432848,   # qx
    0.13853707556273198,    # qy
    -0.6987380989301556,    # qz
    0.6881111027958545,     # qw
]

# ROS TF 坐标系名称
TF_FRAME_BASE = "base_link"
TF_FRAME_J6_FLANGE = "piper_j6_flange"
TF_FRAME_CAMERA = "camera_link"
TF_FRAME_GRASP_TARGET = "grasp_target"

# RealSense 自身 TF：camera_link -> camera_color_optical_frame
# 来源：ros2 run tf2_ros tf2_echo camera_link camera_color_optical_frame
T_CAMLINK_TO_COLOR_OPTICAL = [
    0.0,
    0.015,
    0.0,
    0.5,
    -0.5,
    0.501,
    -0.5,
]

# RealSense 光学坐标系 frame 名称（与 /camera/camera/aligned_depth_to_color/image_raw 一致）
CAMERA_OPTICAL_FRAME = "camera_color_optical_frame"

# RealSense ROS2 相机节点：程序内自动拉起/退出
CAMERA_WS_PATH = "/home/dell/piper_ros"
CAMERA_SETUP_SCRIPT = os.path.join(CAMERA_WS_PATH, "install", "setup.sh")
CAMERA_LAUNCH_CMD = "ros2 launch realsense2_camera rs_align_depth_launch.py"
CAMERA_LAUNCH_SHELL_CMD = (
    f"source {CAMERA_SETUP_SCRIPT} && {CAMERA_LAUNCH_CMD}"
)


def make_pointcloud2(points_xyz, colors_rgb, frame_id, stamp):
    """
    将 (N,3) XYZ 和 (N,3) RGB 数组转换为 PointCloud2（XYZRGB），发布在给定坐标系下。
    """
    if points_xyz.size == 0:
        return None
    pts = np.asarray(points_xyz, dtype=np.float32)
    cols = np.clip(np.asarray(colors_rgb, dtype=np.float32) * 255.0, 0, 255).astype(
        np.uint8
    )
    if pts.shape[0] != cols.shape[0]:
        n = min(pts.shape[0], cols.shape[0])
        pts = pts[:n]
        cols = cols[:n]

    # 按 PCL/ROS 约定打包为 x,y,z,rgb（rgb 为 float32，内部存放 uint32 的 BGR）
    r = cols[:, 0].astype(np.uint32)
    g = cols[:, 1].astype(np.uint32)
    b = cols[:, 2].astype(np.uint32)
    rgb_uint32 = (r << 16) | (g << 8) | b
    rgb_float = rgb_uint32.view(np.float32)

    # 组装结构化数组：x,y,z,rgb
    cloud_arr = np.zeros(
        pts.shape[0],
        dtype=[
            ("x", np.float32),
            ("y", np.float32),
            ("z", np.float32),
            ("rgb", np.float32),
        ],
    )
    cloud_arr["x"] = pts[:, 0]
    cloud_arr["y"] = pts[:, 1]
    cloud_arr["z"] = pts[:, 2]
    cloud_arr["rgb"] = rgb_float

    msg = PointCloud2()
    msg.header = Header()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = cloud_arr.shape[0]
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16  # 3*4 (xyz) + 4 (rgb)
    msg.row_step = msg.point_step * cloud_arr.shape[0]
    msg.is_dense = True
    msg.data = cloud_arr.tobytes()
    return msg


def start_camera_launch():
    """
    在子进程中拉起 RealSense ROS2 节点：source camera_ws/setup.sh && ros2 launch ...
    返回 subprocess.Popen 实例，退出时需调用 stop_camera_launch(proc)。
    """
    if not os.path.isfile(CAMERA_SETUP_SCRIPT):
        print(f"[Camera] 未找到 setup 脚本: {CAMERA_SETUP_SCRIPT}，请检查路径")
        return None
    print("[Camera] 正在拉起 RealSense ROS2 节点...")
    try:
        proc = subprocess.Popen(
            CAMERA_LAUNCH_SHELL_CMD,
            shell=True,
            executable="/bin/bash",
            cwd=CAMERA_WS_PATH,
            start_new_session=True,
            stdout=subprocess.DEVNULL,
            stderr=None,
        )
        print("[Camera] RealSense launch 已启动，等待数秒使节点就绪...")
        time.sleep(5)
        if proc.poll() is not None:
            print("[Camera] launch 进程已异常退出")
            stop_camera_launch(proc)
            return None
        return proc
    except Exception as e:
        print(f"[Camera] 启动失败: {e}")
        return None


def stop_camera_launch(proc, timeout=10):
    """Stop only the process group created by this invocation."""
    if proc is None:
        return
    # start_new_session=True makes the launch PID its process-group ID. Keep
    # signalling this group even if the shell exits before its children.
    for sig, delay in ((signal.SIGINT, 3), (signal.SIGTERM, timeout), (signal.SIGKILL, 2)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            break
        try:
            proc.wait(timeout=delay)
        except subprocess.TimeoutExpired:
            continue
    if proc.stderr is not None:
        proc.stderr.close()


# 无保存文件时的 fallback：相机在基座系下的齐次矩阵（仅当未按 D 记录过时使用）
T_BASE_CAM_FALLBACK = np.array(
    [
        [-0.043365, -0.977782, 0.205091, 0.196176],
        [-0.989188, 0.013236, -0.146053, 0.238188],
        [0.140093, -0.209207, -0.967784, 0.219417],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float32,
)


def euler_to_rotation_matrix(roll, pitch, yaw):
    """欧拉角 Z-Y-X (rad) -> 3x3 旋转矩阵"""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    R = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    return R


def rotation_matrix_to_euler(R):
    """3x3 旋转矩阵 -> Z-Y-X 欧拉角 (roll, pitch, yaw) rad"""
    sy = -R[2, 0]
    pitch = np.arcsin(np.clip(sy, -1.0, 1.0))
    cp = np.cos(pitch)
    if np.abs(cp) > 1e-6:
        yaw = np.arctan2(R[1, 0], R[0, 0])
        roll = np.arctan2(R[2, 1], R[2, 2])
    else:
        yaw = 0.0
        roll = np.arctan2(-R[0, 1], R[1, 1])
    return roll, pitch, yaw


def pose_to_homogeneous_matrix(pose):
    """[x,y,z,roll,pitch,yaw] -> 4x4 齐次矩阵"""
    pose = np.asarray(pose, dtype=np.float64)
    if pose.shape != (6,) or not np.isfinite(pose).all():
        raise ValueError("法兰位姿必须为 6 个有限数值")
    x, y, z = pose[0], pose[1], pose[2]
    roll, pitch, yaw = pose[3], pose[4], pose[5]
    R = euler_to_rotation_matrix(roll, pitch, yaw)
    T = np.eye(4, dtype=np.float32)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def homogeneous_to_pose(T):
    """4x4 齐次矩阵 -> [x,y,z,roll,pitch,yaw] (m, rad)"""
    x, y, z = T[0, 3], T[1, 3], T[2, 3]
    R = T[:3, :3]
    roll, pitch, yaw = rotation_matrix_to_euler(R)
    return [float(x), float(y), float(z), float(roll), float(pitch), float(yaw)]


def flange_pose_error(target, actual):
    position_error = float(np.linalg.norm(np.asarray(target[:3]) - np.asarray(actual[:3])))
    R_target = euler_to_rotation_matrix(*target[3:])
    R_actual = euler_to_rotation_matrix(*actual[3:])
    cos_angle = (np.trace(R_target.T @ R_actual) - 1.0) * 0.5
    rotation_error = float(np.arccos(np.clip(cos_angle, -1.0, 1.0)))
    return position_error, rotation_error


def wait_for_flange_pose(robot, target, timeout=MOTION_TIMEOUT):
    time.sleep(0.2)
    start_t = time.monotonic()
    while time.monotonic() - start_t < timeout:
        actual_msg = robot.get_flange_pose()
        if actual_msg is not None:
            position_error, rotation_error = flange_pose_error(target, actual_msg.msg)
            if position_error <= 0.01 and rotation_error <= np.deg2rad(5.0):
                return True
        time.sleep(0.1)
    actual_msg = robot.get_flange_pose()
    actual = actual_msg.msg if actual_msg is not None else None
    print(f"[Robot] 法兰位姿未到位: target={target}, actual={actual}")
    return False


def wait_for_joint_angles(robot, target, timeout=MOTION_TIMEOUT):
    time.sleep(0.2)
    start_t = time.monotonic()
    target_array = np.asarray(target, dtype=np.float64)
    while time.monotonic() - start_t < timeout:
        actual_msg = robot.get_joint_angles()
        if actual_msg is not None:
            error = (np.asarray(actual_msg.msg) - target_array + np.pi) % (2.0 * np.pi) - np.pi
            if np.max(np.abs(error)) <= 0.03:
                return True
        time.sleep(0.1)
    actual_msg = robot.get_joint_angles()
    actual = actual_msg.msg if actual_msg is not None else None
    print(f"[Robot] 关节角未到位: target={target}, actual={actual}")
    return False


def quat_pose_to_homogeneous_matrix(pose7):
    """[x, y, z, qx, qy, qz, qw] -> 4x4 齐次矩阵"""
    x, y, z = pose7[0], pose7[1], pose7[2]
    qx, qy, qz, qw = pose7[3], pose7[4], pose7[5], pose7[6]
    R = quaternion_to_rotation_matrix(qx, qy, qz, qw)
    T = np.eye(4, dtype=np.float32)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def quaternion_to_rotation_matrix(qx, qy, qz, qw):
    """四元数 (x, y, z, w) -> 3x3 旋转矩阵"""
    q = np.asarray([qx, qy, qz, qw], dtype=np.float64)
    norm = np.linalg.norm(q)
    if not np.isfinite(q).all() or norm < 1e-12:
        raise ValueError("无效标定四元数")
    qx, qy, qz, qw = q / norm
    return np.array(
        [
            [
                1.0 - 2.0 * (qy * qy + qz * qz),
                2.0 * (qx * qy - qz * qw),
                2.0 * (qx * qz + qy * qw),
            ],
            [
                2.0 * (qx * qy + qz * qw),
                1.0 - 2.0 * (qx * qx + qz * qz),
                2.0 * (qy * qz - qx * qw),
            ],
            [
                2.0 * (qx * qz - qy * qw),
                2.0 * (qy * qz + qx * qw),
                1.0 - 2.0 * (qx * qx + qy * qy),
            ],
        ],
        dtype=np.float32,
    )


def rotation_matrix_to_quaternion(R):
    """3x3 旋转矩阵 -> 四元数 (qx, qy, qz, qw)"""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        qw = 0.25 / s
        qx = (R[2, 1] - R[1, 2]) * s
        qy = (R[0, 2] - R[2, 0]) * s
        qz = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    return (float(qx), float(qy), float(qz), float(qw))


def load_T_result_from_saved_j6():
    """
    从 POSE_SAVE_FILE 加载 J6 法兰位姿，与 J6_TO_CAMERA 相乘得到 T_result（相机在基座系下）。
    若文件不存在或解析失败则返回 None，调用方用 T_BASE_CAM_FALLBACK。
    """
    if not os.path.exists(POSE_SAVE_FILE):
        return None
    try:
        with open(POSE_SAVE_FILE, "r", encoding="utf-8") as f:
            recorded_j6_pose = json.load(f)
        T_j6 = pose_to_homogeneous_matrix(recorded_j6_pose)
        T_j6_to_camera = quat_pose_to_homogeneous_matrix(J6_TO_CAMERA)
        T_result = np.matmul(T_j6, T_j6_to_camera).astype(np.float32)
        return T_result
    except Exception as e:
        print(f"[T_result] 加载 J6 位姿失败: {e}，将使用 fallback 矩阵")
        return None


def load_shared_grab_observation(path=OBSERVATION_PROFILE_FILE, require_ready=True):
    """读取共享配置 grab.joint_degrees，返回弧度关节角；require_ready 时 execution_ready 非 true 则拒绝。"""
    with open(path, encoding="utf-8") as f:
        profile = json.load(f)
    if profile.get("angle_unit") != "degree":
        raise ValueError("共享观察配置 angle_unit 必须为 degree")
    degrees = np.asarray(profile["grab"]["joint_degrees"], dtype=np.float64)
    if degrees.shape != (6,) or not np.isfinite(degrees).all():
        raise ValueError("共享观察配置 grab.joint_degrees 必须为 6 个有限数")
    if require_ready and profile.get("execution_ready") is not True:
        raise RuntimeError("共享观察配置 execution_ready 不是 true，未经实机验证不下发")
    return np.deg2rad(degrees).tolist()


def init_robot_and_gripper():
    """
    初始化机械臂与夹爪（与 heihei 一致）。失败时返回 (None, None)，主程序可仅做视觉。
    """
    robot = end_effector = None
    try:
        from pyAgxArm import create_agx_arm_config, AgxArmFactory

        cfg = create_agx_arm_config(
            robot=ROBOT_TYPE,
            comm="can",
            channel=CAN_CHANNEL,
            bitrate=1000000,
            auto_connect=True,
        )
        robot = AgxArmFactory.create_arm(cfg)
        end_effector = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
        robot.connect(start_read_thread=True)
        time.sleep(0.5)
        if not robot.is_ok():
            raise ConnectionError("机械臂通信异常")
        if not end_effector.is_ok():
            raise ConnectionError("夹爪通信异常")
        status = robot.get_arm_status()
        ctrl_mode = status.msg.ctrl_mode if status is not None else None
        if getattr(ctrl_mode, "value", ctrl_mode) == 2:
            robot.reset()
            time.sleep(0.5)
            robot.set_follower_mode()
            time.sleep(0.5)
        robot.set_tcp_offset(TCP_OFFSET)
        # 使能
        for _ in range(1000):
            if robot.enable(joint_index=255):
                break
            time.sleep(0.01)
        else:
            raise TimeoutError("关节使能超时")
        robot.set_speed_percent(SPEED_PERCENT)
        robot.set_motion_mode(robot.OPTIONS.MOTION_MODE.P)
        print("[Robot] 机械臂与夹爪初始化完成")
        return robot, end_effector
    except Exception as e:
        safe_shutdown_robot(robot, end_effector)
        print(f"[Robot] 初始化失败（将仅做视觉，不控制机械臂）: {e}")
        return None, None


def compute_grasp_from_pca_aabb(pts_base, gripper_max_opening=0.1):
    """
    参考 demo.hpp / AABBGraspPlanner：3D PCA → 主轴系 AABB → 最短边作为夹持方向(Z) → 调整坐标系 →
    Z 轴朝“远离原点”的方向（与 C++ 实现一致）。
    输入点云应为滤波后、基座系下的点云；返回 (center, R_grasp) 或 None。
    """
    pts = np.asarray(pts_base, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3 or pts.shape[0] < 4 or not np.isfinite(pts).all():
        return None
    # 1) 中心点（对应 pcl::compute3DCentroid）
    pca_centroid = np.mean(pts, axis=0)
    # 2) 协方差矩阵（PCL 归一化：除以 n-1）
    centered = pts - pca_centroid
    covariance = (centered.T @ centered) / max(centered.shape[0] - 1, 1)
    # 3) 特征值、特征向量（对应 Eigen::SelfAdjointEigenSolver）
    eigen_values, eigen_vectors = np.linalg.eigh(covariance)
    # 4) 确保特征向量构成右手坐标系（与 demo 完全一致）
    ev = eigen_vectors
    ev = ev.copy()
    ev[:, 2] = np.cross(ev[:, 0], ev[:, 1])
    ev[:, 1] = np.cross(ev[:, 2], ev[:, 0])
    ev[:, 0] = np.cross(ev[:, 1], ev[:, 2])
    for i in range(3):
        n = np.linalg.norm(ev[:, i])
        if n > 1e-10:
            ev[:, i] = ev[:, i] / n
    # 5) 按特征值降序排列特征向量（demo: indices 使 eigenValuesPCA(indices[j]) > eigenValuesPCA(indices[i]) 则 swap）
    indices = np.argsort(eigen_values)[::-1]
    sorted_eigen_vectors = ev[:, indices].copy()
    # 6) 确保右手系（行列式为正）
    if np.linalg.det(sorted_eigen_vectors) < 0:
        sorted_eigen_vectors[:, 2] = -sorted_eigen_vectors[:, 2]
    # 7) 变换矩阵：tm 的 3x3 = R^T，平移 = -R^T @ centroid；local = R^T @ (p - centroid)
    R = sorted_eigen_vectors
    local_pts = (R.T @ (pts - pca_centroid).T).T
    # 8) 变换后点云的 AABB（对应 getMinMax3D）
    min_pt = np.min(local_pts, axis=0)
    max_pt = np.max(local_pts, axis=0)
    aabb_length_x = float(max_pt[0] - min_pt[0])
    aabb_width_y = float(max_pt[1] - min_pt[1])
    aabb_height_z = float(max_pt[2] - min_pt[2])
    # 9) 最短边作为夹持方向
    min_dimension = min(aabb_length_x, aabb_width_y, aabb_height_z)
    if min_dimension > gripper_max_opening:
        return None
    if min_dimension == aabb_length_x:
        grasp_axis = 0
    elif min_dimension == aabb_width_y:
        grasp_axis = 1
    else:
        grasp_axis = 2
    # 10) AABB 中心转回世界系（tm_inv 的 3x3 = R，平移 = centroid）
    aabb_center_local = (min_pt + max_pt) * 0.5
    aabb_center_global = R @ aabb_center_local + pca_centroid
    center = np.array(aabb_center_global, dtype=np.float32)
    # 11) 抓取方向 = tm_inv 的 3x3 = R（列为主方向）
    rotation_matrix = R.copy()
    # 12) 根据夹持方向调整坐标系：机械爪夹持方向为 Z（与 demo 一致）
    if grasp_axis == 0:
        # 新 Z = 原 X（夹持），新 X = 原 Y，新 Y = 原 Z
        adjusted = np.column_stack([
            rotation_matrix[:, 1],
            rotation_matrix[:, 2],
            rotation_matrix[:, 0],
        ])
        rotation_matrix = adjusted
    elif grasp_axis == 1:
        # 新 Z = 原 Y（夹持），新 X = 原 Z，新 Y = 原 X
        adjusted = np.column_stack([
            rotation_matrix[:, 2],
            rotation_matrix[:, 0],
            rotation_matrix[:, 1],
        ])
        rotation_matrix = adjusted
    # grasp_axis == 2 不调整
    # 13) 确保 Z 轴“远离原点”方向（与 demo.hpp 一致）
    z_axis = rotation_matrix[:, 2]
    position_vector = center.astype(np.float64)
    norm_pos = np.linalg.norm(position_vector)
    if norm_pos > 1e-8:
        dot_product = float(z_axis.dot(position_vector / norm_pos))
        if dot_product < 0.0:
            rotation_matrix[:, 2] = -rotation_matrix[:, 2]
            rotation_matrix[:, 0] = -rotation_matrix[:, 0]
    # 14) 正交化（demo 中 determinant 偏离 1 时用 QR 修正）
    det = np.linalg.det(rotation_matrix)
    if abs(det - 1.0) > 0.1:
        Q, _ = np.linalg.qr(rotation_matrix)
        rotation_matrix = Q.copy()
        if np.linalg.det(rotation_matrix) < 0:
            rotation_matrix[:, 2] = -rotation_matrix[:, 2]
    R_grasp = np.array(rotation_matrix, dtype=np.float32)
    return center, R_grasp


def align_grasp_x_toward_base(R_grasp, T_cam_to_base):
    """
    调整抓取姿态旋转矩阵，使 x 轴朝向 base_link 一侧。
    T_cam_to_base: 4x4 齐次矩阵，将点从 camera_color_optical_frame 变换到 base_link。
    若当前 x 轴背向 base，则翻转 x、y 以保持右手系。
    """
    T_base_to_cam = np.linalg.inv(np.asarray(T_cam_to_base, dtype=np.float64))
    base_origin_in_cam = T_base_to_cam[:3, 3]
    n = np.linalg.norm(base_origin_in_cam)
    if n < 1e-6:
        return np.asarray(R_grasp, dtype=np.float32)
    dir_to_base = base_origin_in_cam / n
    R = np.asarray(R_grasp, dtype=np.float64).copy()
    if np.dot(R[:, 0], dir_to_base) < 0.0:
        R[:, 0] = -R[:, 0]
        R[:, 1] = -R[:, 1]  # 保持右手系
    return R.astype(np.float32)


def save_pose_to_file(j6_pose):
    """Validate and atomically replace the observation pose."""
    pose_to_homogeneous_matrix(j6_pose)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8",
                                         dir=os.path.dirname(POSE_SAVE_FILE),
                                         delete=False) as f:
            temporary = f.name
            json.dump(list(j6_pose), f, indent=4)
        os.replace(temporary, POSE_SAVE_FILE)
    finally:
        if temporary is not None and os.path.exists(temporary):
            os.unlink(temporary)
    print(f"[Robot] J6 法兰位姿已保存: {POSE_SAVE_FILE}")


def safe_shutdown_robot(robot, end_effector, *, completed=False):
    """Stop an interrupted motion, keep grip/holding torque, release CAN resources."""
    if robot is None:
        return
    try:
        if not completed:
            robot.electronic_emergency_stop()
    except Exception as exc:
        print(f"[Robot] 停止请求失败: {exc}")
    finally:
        try:
            robot.disconnect()
        except Exception as exc:
            print(f"[Robot] 断开连接失败: {exc}")


def sam_results_to_masklet_outputs(results, img_h, img_w):
    """
    将 SAM3 的结果格式转换为 visualization_utils.render_masklet_frame 所需格式。
    results 需要包含:
      - "scores": list[Tensor]
      - "boxes":  list[Tensor]，XYXY 像素坐标
      - "masks":  list[Tensor]，形状 [1, H, W]
    """
    outputs = {
        "out_boxes_xywh": [],
        "out_probs": [],
        "out_obj_ids": [],
        "out_binary_masks": [],
    }

    num_objs = len(results.get("scores", []))
    for i in range(num_objs):
        score = results["scores"][i].item()
        box_xyxy = results["boxes"][i].cpu().numpy()
        x1, y1, x2, y2 = box_xyxy

        # 归一化 XYWH
        x = x1 / img_w
        y = y1 / img_h
        w = (x2 - x1) / img_w
        h = (y2 - y1) / img_h

        mask_tensor = results["masks"][i].squeeze(0).cpu()
        mask_np = mask_tensor.numpy()
        # 如果是概率图，简单阈值为 0.5
        if mask_np.dtype != np.bool_:
            mask_np = mask_np > 0.5

        outputs["out_boxes_xywh"].append([x, y, w, h])
        outputs["out_probs"].append(score)
        outputs["out_obj_ids"].append(i)
        outputs["out_binary_masks"].append(mask_np.astype(np.uint8))

    return outputs


def sam_worker(
    input_q: mp.Queue,
    output_q: mp.Queue,
    prompt_q: mp.Queue,
    initial_prompt: str = "person",
):
    """
    子进程：专门跑 SAM3 推理（在 GPU 上），避免与 RealSense 的 C++/CUDA 冲突。
    """
    import gc
    import torch
    from sam3 import build_sam3_image_model
    from sam3.model.sam3_image_processor import Sam3Processor
    from sam3.visualization_utils import render_masklet_frame

    device = "cuda" if torch.cuda.is_available() else "cpu"
    print(f"[SAM Worker] 使用设备: {device}")

    checkpoint_path = (
        "/home/dell/.cache/modelscope/hub/models/facebook/sam3/sam3.pt"
    )
    print(f"[SAM Worker] 加载 SAM3 模型: {checkpoint_path}")
    model = build_sam3_image_model(
        device=device,
        checkpoint_path=checkpoint_path,
        load_from_HF=False,
    )
    processor = Sam3Processor(model, confidence_threshold=0.5)
    print("[SAM Worker] 模型加载完成，开始等待图像帧...")

    current_prompt = initial_prompt
    print(f"[SAM Worker] 初始文本提示: '{current_prompt}'")

    # 用于控制显存清理的计数器
    frame_count = 0
    CACHE_CLEAR_INTERVAL = 30  # 每 30 帧清理一次显存缓存

    with torch.no_grad():
        while True:
            # 使用timeout定期检查退出信号，提高响应速度
            try:
                packet = input_q.get(timeout=1.0)
            except queue.Empty:
                # 超时后继续循环，检查是否应该退出
                continue

            if packet is None:
                print("[SAM Worker] 收到退出信号，结束进程。")
                break

            frame_rgb = packet["rgb"]

            # 无阻塞检查是否有新的 prompt
            try:
                while True:
                    new_prompt = prompt_q.get_nowait()
                    if isinstance(new_prompt, str) and new_prompt.strip():
                        current_prompt = new_prompt.strip()
                        print(f"[SAM Worker] 更新文本提示: '{current_prompt}'")
            except queue.Empty:
                pass

            h, w = frame_rgb.shape[:2]
            pil_image = PILImage.fromarray(frame_rgb)

            try:
                state = processor.set_image(pil_image)
                processor.reset_all_prompts(state)
                state = processor.set_text_prompt(state=state, prompt=current_prompt)

                sam_outputs = sam_results_to_masklet_outputs(
                    state, img_h=h, img_w=w
                )
                overlay_rgb = render_masklet_frame(
                    frame_rgb, sam_outputs, frame_idx=None, alpha=0.5
                )

                # 为每个目标分别保留掩码，便于单独生成点云和 AABB/OBB
                per_object_masks = []
                for m in sam_outputs["out_binary_masks"]:
                    if m.shape[0] != h or m.shape[1] != w:
                        m = cv2.resize(
                            m.astype(np.uint8),
                            (w, h),
                            interpolation=cv2.INTER_NEAREST,
                        )
                    per_object_masks.append(m.astype(np.uint8))

                # 队列满就丢弃旧结果，只保留最新的
                try:
                    while True:
                        output_q.get_nowait()
                except queue.Empty:
                    pass
                output_q.put_nowait(
                    {
                        "snapshot": packet,
                        "prompt": current_prompt,
                        "overlay": overlay_rgb,
                        "masks": per_object_masks,
                        "ids": sam_outputs["out_obj_ids"],
                    }
                )

                # 定期清理显存缓存，防止 OOM
                frame_count += 1
                if device == "cuda" and frame_count % CACHE_CLEAR_INTERVAL == 0:
                    torch.cuda.empty_cache()
                    gc.collect()

            except Exception as e:
                raise RuntimeError(f"SAM 推理失败: {e}") from e


class RealSenseAlignAdvanced:
    def __init__(
        self,
        text_prompt: str,
        sam_input_q: mp.Queue,
        sam_output_q: mp.Queue,
        prompt_q: mp.Queue,
        robot=None,
        end_effector=None,
        node=None,
        tf_broadcaster=None,
        auto_mode=False,
        observation_joints=None,
    ):
        # 机械臂（可选）：None 时仅视觉，不下发抓取
        self.robot = robot
        self.end_effector = end_effector
        # ROS2 TF 发布（可选）
        self._node = node
        self._tf_broadcaster = tf_broadcaster
        self._T_j6_to_camera = quat_pose_to_homogeneous_matrix(J6_TO_CAMERA)
        # RealSense TF：camera_link -> camera_color_optical_frame 及其逆
        self._T_camlink_to_optical = quat_pose_to_homogeneous_matrix(
            T_CAMLINK_TO_COLOR_OPTICAL
        )
        self._T_optical_to_camlink = np.linalg.inv(self._T_camlink_to_optical)
        # 相机在基座系下：优先用 J6×J6_TO_CAMERA，无文件则用 fallback
        self.T_result = load_T_result_from_saved_j6()
        if self.T_result is None:
            self.T_result = T_BASE_CAM_FALLBACK.copy()
            print("[T_result] 使用 fallback 矩阵，建议在 heihei 中按 D 记录位姿并保存")
        else:
            print("[T_result] 已从 J6 位姿文件加载并计算 T_result")
        # 按 p 计算出的最佳抓取姿态（基座系 4x4），按 g 时下发
        self.best_grasp_T = None
        self.best_grasp_snapshot = None
        # 主臂/普通模式及记录的 J6 位姿（A/D/S/X 与 heihei 一致）
        self.is_master_mode = False
        self.recorded_j6_pose = None
        if os.path.exists(POSE_SAVE_FILE):
            try:
                with open(POSE_SAVE_FILE, "r", encoding="utf-8") as f:
                    self.recorded_j6_pose = json.load(f)
            except Exception:
                pass
        # 共享关节观察位姿（弧度）；None 时观察使用 recorded_j6_pose 的 move_p
        self.observation_joints = observation_joints

        # 深度裁剪参数（用于去背景）
        self.depth_clipping_distance = 1.0  # 默认裁剪距离（米）
        self.running = False
        # 自动化模式（--auto）：状态机 self._auto_state，时间戳 self._auto_state_ts
        self.auto_mode = bool(auto_mode)
        self._auto_state = 0  # 0=等SAM就绪 1=q 2=等待识别 3=p 4=delay2s 5=e 6=s 8=退出 10=识别失败 11=失败退出
        self._auto_state_ts = 0.0
        self._auto_p_retries = 0
        self.last_snapshot = None
        self._last_attempt_id = None
        self._minimum_capture_time = 0.0
        self._last_progress = time.monotonic()
        self.workflow_completed = False

        # 点云与抓取可视化发布（基于 /camera/camera/aligned_depth_to_color/image_raw，坐标系为 camera_color_optical_frame）
        if _ROS_AVAILABLE and self._node is not None:
            self._pcd_pub = self._node.create_publisher(
                PointCloud2, "sam3_grasp_cloud", 1
            )
            self._aabb_marker_pub = self._node.create_publisher(
                Marker, "sam3_aabb_marker", 1
            )
            self._grasp_axes_pub = self._node.create_publisher(
                Marker, "sam3_grasp_axes", 1
            )
            self._grasp_pose_pub = self._node.create_publisher(
                PoseStamped, "sam3_grasp_pose", 1
            )
            self._marker_array_pub = self._node.create_publisher(
                MarkerArray, "sam3_aabb_marker_array", 1
            )
        else:
            self._pcd_pub = None
            self._marker_array_pub = None

        # OpenCV窗口配置
        self.window_name = "RealSense + SAM3 Realtime"
        self.headless = self.auto_mode
        if not self.headless:
            self._create_window()

        # SAM queues and camera state are initialized below.

        # SAM3 推理相关（通过子进程通信）
        self.text_prompt = text_prompt
        self.sam_input_q = sam_input_q
        self.sam_output_q = sam_output_q
        self.prompt_q = prompt_q
        self.last_overlay_bgr = None
        # SAM3 掩码与 ID（按目标分别保存，便于单独点云/AABB 处理）
        self.last_masks = None  # list[np.ndarray]
        self.last_obj_ids = None  # list[int]

        # 相机内参（首次帧时初始化，用于点云反投影）
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None
        # 帧计数器（仅用于调试打印，不影响功能）
        self.frame_counter = 0

        # ROS 相机订阅（使用 RealSense 对齐后的深度图与对应的相机内参）
        self.bridge = CvBridge() if _ROS_AVAILABLE and self._node is not None else None
        self._latest_color = None  # BGR8, np.ndarray[h,w,3]
        self._latest_depth = None  # uint16, 对齐到彩色，np.ndarray[h,w]
        self._have_cam_info = False
        self._color_stamp = self._depth_stamp = None
        self._color_received = self._depth_received = 0.0
        self._depth_scale_ros = DEPTH_SCALE_ROS

        # pyrealsense2 直连模式（当 ROS2 不可用时的回退方案）
        self._rs_pipeline = None
        self._rs_align = None
        self._use_direct_rs = not (_ROS_AVAILABLE and self._node is not None)
        if self._use_direct_rs:
            try:
                self._rs_pipeline = rs.pipeline()
                rs_config = rs.config()
                rs_config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
                rs_config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
                profile = self._rs_pipeline.start(rs_config)
                self._rs_align = rs.align(rs.stream.color)
                # 从 pyrealsense2 获取相机内参
                color_stream = profile.get_stream(rs.stream.color)
                intrinsics = color_stream.as_video_stream_profile().get_intrinsics()
                self.fx = intrinsics.fx
                self.fy = intrinsics.fy
                self.cx = intrinsics.ppx
                self.cy = intrinsics.ppy
                self._have_cam_info = True
                depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
                self._depth_scale_direct = depth_scale
                print(f"[Direct RS] pyrealsense2 直连模式已启动")
                print(f"[Intrinsics] fx={self.fx:.2f}, fy={self.fy:.2f}, cx={self.cx:.2f}, cy={self.cy:.2f} (from pyrealsense2)")
                # 预热几帧
                for _ in range(30):
                    self._rs_pipeline.wait_for_frames()
                print("[Direct RS] 预热完成，开始实时推理")
            except Exception as e:
                print(f"[Direct RS] pyrealsense2 初始化失败: {e}")
                if self._rs_pipeline is not None:
                    try:
                        self._rs_pipeline.stop()
                    except Exception:
                        pass
                raise RuntimeError("RealSense 初始化失败") from e

        if _ROS_AVAILABLE and self._node is not None and self.bridge is not None:
            # 颜色图
            self._color_sub = self._node.create_subscription(
                Image,
                "/camera/camera/color/image_raw",
                self._color_cb,
                qos_profile_sensor_data,
            )
            # 已对齐到彩色的深度图
            self._depth_sub = self._node.create_subscription(
                Image,
                "/camera/camera/aligned_depth_to_color/image_raw",
                self._depth_cb,
                qos_profile_sensor_data,
            )
            # 对齐深度图的相机内参（/camera/camera/aligned_depth_to_color/camera_info）
            self._caminfo_sub = self._node.create_subscription(
                CameraInfo,
                "/camera/camera/aligned_depth_to_color/camera_info",
                self._caminfo_cb,
                qos_profile_sensor_data,
            )

    def _create_window(self):
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window_name, 1280, 720)
        # 创建滑块控制裁剪距离（0~6米，步长0.01）
        cv2.createTrackbar(
            "Depth Clip (m)", self.window_name, 100, 600, self.on_trackbar_change
        )


    def _color_cb(self, msg: Image):
        if self.bridge is None:
            return
        try:
            # RealSense ROS 默认编码为 rgb8/bgr8，这里统一转成 BGR，便于 OpenCV 使用
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self._latest_color = cv_image
            self._color_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self._color_received = time.monotonic()
        except Exception as e:
            print(f"[ROS Camera] 颜色图转换失败: {e}")

    def _depth_cb(self, msg: Image):
        if self.bridge is None:
            return
        try:
            # 深度图通常为 16UC1（单位 mm），保留为 uint16，在主循环中乘以 DEPTH_SCALE_ROS 得到米
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            if msg.encoding not in ("16UC1", "32FC1"):
                raise ValueError(f"不支持的深度编码: {msg.encoding}")
            self._depth_scale_ros = 1.0 if msg.encoding == "32FC1" else DEPTH_SCALE_ROS
            self._latest_depth = depth
            self._depth_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self._depth_received = time.monotonic()
        except Exception as e:
            print(f"[ROS Camera] 深度图转换失败: {e}")

    def _caminfo_cb(self, msg: CameraInfo):
        # 只在首次收到时初始化内参
        if self._have_cam_info:
            return
        # msg.k 是长度为 9 的数组，不能直接在 if 中作为布尔判定
        if len(msg.k) == 9 and np.isfinite(msg.k).all() and msg.k[0] > 0 and msg.k[4] > 0:
            self.fx = float(msg.k[0])
            self.fy = float(msg.k[4])
            self.cx = float(msg.k[2])
            self.cy = float(msg.k[5])
            self._have_cam_info = True
            print(
                f"[Intrinsics] fx={self.fx:.2f}, fy={self.fy:.2f}, cx={self.cx:.2f}, cy={self.cy:.2f} (from ROS CameraInfo)"
            )

    def _publish_tf(self):
        """发布参与坐标变换的 ROS TF：base_link -> piper_j6_flange -> camera，以及 base_link -> grasp_target（若有）."""
        if not _ROS_AVAILABLE or self._node is None or self._tf_broadcaster is None:
            return
        stamp = self._node.get_clock().now().to_msg()
        # 当前 J6 位姿：有机械臂则实时读取，否则用记录的位姿
        j6_pose = None
        if self.robot is not None and not self.is_master_mode:
            fp = self.robot.get_flange_pose()
            if fp is not None and len(fp.msg) >= 6:
                j6_pose = list(fp.msg)
        if j6_pose is None and self.recorded_j6_pose is not None:
            j6_pose = self.recorded_j6_pose
        if j6_pose is not None:
            t_j6 = TransformStamped()
            t_j6.header.stamp = stamp
            t_j6.header.frame_id = TF_FRAME_BASE
            t_j6.child_frame_id = TF_FRAME_J6_FLANGE
            t_j6.transform.translation.x = float(j6_pose[0])
            t_j6.transform.translation.y = float(j6_pose[1])
            t_j6.transform.translation.z = float(j6_pose[2])
            R = euler_to_rotation_matrix(j6_pose[3], j6_pose[4], j6_pose[5])
            qx, qy, qz, qw = rotation_matrix_to_quaternion(R)
            t_j6.transform.rotation.x = qx
            t_j6.transform.rotation.y = qy
            t_j6.transform.rotation.z = qz
            t_j6.transform.rotation.w = qw
            self._tf_broadcaster.sendTransform(t_j6)
        # 固定：piper_j6_flange -> camera_link
        # 已标定外参为：piper_j6_flange -> camera_color_optical_frame（J6_TO_CAMERA）
        # RealSense 自身发布：camera_link -> camera_color_optical_frame（T_CAMLINK_TO_COLOR_OPTICAL）
        # 这里发布的是：piper_j6_flange -> camera_link = (piper_j6_flange -> optical) * (optical -> camera_link)
        Tc = self._T_j6_to_camera @ self._T_optical_to_camlink
        tc = TransformStamped()
        tc.header.stamp = stamp
        tc.header.frame_id = TF_FRAME_J6_FLANGE
        tc.child_frame_id = TF_FRAME_CAMERA
        tc.transform.translation.x = float(Tc[0, 3])
        tc.transform.translation.y = float(Tc[1, 3])
        tc.transform.translation.z = float(Tc[2, 3])
        qx, qy, qz, qw = rotation_matrix_to_quaternion(Tc[:3, :3])
        tc.transform.rotation.x = qx
        tc.transform.rotation.y = qy
        tc.transform.rotation.z = qz
        tc.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(tc)
        # 若有最佳抓取姿态：base_link -> grasp_target
        if self.best_grasp_T is not None:
            tg = TransformStamped()
            tg.header.stamp = stamp
            tg.header.frame_id = TF_FRAME_BASE
            tg.child_frame_id = TF_FRAME_GRASP_TARGET
            tg.transform.translation.x = float(self.best_grasp_T[0, 3])
            tg.transform.translation.y = float(self.best_grasp_T[1, 3])
            tg.transform.translation.z = float(self.best_grasp_T[2, 3])
            qx, qy, qz, qw = rotation_matrix_to_quaternion(self.best_grasp_T[:3, :3])
            tg.transform.rotation.x = qx
            tg.transform.rotation.y = qy
            tg.transform.rotation.z = qz
            tg.transform.rotation.w = qw
            self._tf_broadcaster.sendTransform(tg)

    def _publish_aabb_marker(self, min_pt, max_pt, R_obb, center_obb, frame_id):
        """在 RViz 中可视化 AABB/OBB 盒（用 CUBE marker 表示）。"""
        if not _ROS_AVAILABLE or self._node is None or self._aabb_marker_pub is None:
            return
        stamp = self._node.get_clock().now().to_msg()
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = frame_id
        marker.ns = "sam3_aabb"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position.x = float(center_obb[0])
        marker.pose.position.y = float(center_obb[1])
        marker.pose.position.z = float(center_obb[2])
        qx, qy, qz, qw = rotation_matrix_to_quaternion(R_obb)
        marker.pose.orientation.x = qx
        marker.pose.orientation.y = qy
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw

        marker.scale.x = float(max_pt[0] - min_pt[0])
        marker.scale.y = float(max_pt[1] - min_pt[1])
        marker.scale.z = float(max_pt[2] - min_pt[2])
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.4
        marker.lifetime = BuiltinDuration(sec=0, nanosec=0)  # 0 = 常驻不自动删除
        self._aabb_marker_pub.publish(marker)

    def _make_aabb_marker(self, min_pt, max_pt, R_obb, center_obb, frame_id, marker_id=0):
        """构造 AABB CUBE Marker（用于加入 MarkerArray），不发布。"""
        if not _ROS_AVAILABLE or self._node is None:
            return None
        stamp = self._node.get_clock().now().to_msg()
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = frame_id
        marker.ns = "sam3_aabb"
        marker.id = int(marker_id)
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose.position.x = float(center_obb[0])
        marker.pose.position.y = float(center_obb[1])
        marker.pose.position.z = float(center_obb[2])
        qx, qy, qz, qw = rotation_matrix_to_quaternion(R_obb)
        marker.pose.orientation.x = qx
        marker.pose.orientation.y = qy
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw
        marker.scale.x = float(max_pt[0] - min_pt[0])
        marker.scale.y = float(max_pt[1] - min_pt[1])
        marker.scale.z = float(max_pt[2] - min_pt[2])
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.4
        marker.lifetime = BuiltinDuration(sec=0, nanosec=0)
        return marker

    def _publish_grasp_pose_markers(self, center, R_grasp, frame_id):
        """发布抓取姿态：PoseStamped + 轴线 Marker，供 RViz 可视化。"""
        if not _ROS_AVAILABLE or self._node is None:
            return
        stamp = self._node.get_clock().now().to_msg()

        # PoseStamped
        if self._grasp_pose_pub is not None:
            pose_msg = PoseStamped()
            pose_msg.header.stamp = stamp
            pose_msg.header.frame_id = frame_id
            pose_msg.pose.position.x = float(center[0])
            pose_msg.pose.position.y = float(center[1])
            pose_msg.pose.position.z = float(center[2])
            qx, qy, qz, qw = rotation_matrix_to_quaternion(R_grasp)
            pose_msg.pose.orientation.x = qx
            pose_msg.pose.orientation.y = qy
            pose_msg.pose.orientation.z = qz
            pose_msg.pose.orientation.w = qw
            self._grasp_pose_pub.publish(pose_msg)

        # 轴线 Marker（LINE_LIST）
        if self._grasp_axes_pub is not None:
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = frame_id
            marker.ns = "sam3_grasp_axes"
            marker.id = 0
            marker.type = Marker.LINE_LIST
            marker.action = Marker.ADD

            marker.pose.position.x = float(center[0])
            marker.pose.position.y = float(center[1])
            marker.pose.position.z = float(center[2])
            qx, qy, qz, qw = rotation_matrix_to_quaternion(R_grasp)
            marker.pose.orientation.x = qx
            marker.pose.orientation.y = qy
            marker.pose.orientation.z = qz
            marker.pose.orientation.w = qw

            marker.scale.x = 0.005  # 线宽
            axis_len = 0.1

            # 定义局部坐标下的三条轴
            from geometry_msgs.msg import Point as GeoPoint  # local alias

            def p(x, y, z):
                pt = GeoPoint()
                pt.x = float(x)
                pt.y = float(y)
                pt.z = float(z)
                return pt

            x_start, x_end = p(0, 0, 0), p(axis_len, 0, 0)
            y_start, y_end = p(0, 0, 0), p(0, axis_len, 0)
            z_start, z_end = p(0, 0, 0), p(0, 0, axis_len)

            marker.points = [x_start, x_end, y_start, y_end, z_start, z_end]

            from std_msgs.msg import ColorRGBA

            xr = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
            yr = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
            zr = ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0)
            marker.colors = [xr, xr, yr, yr, zr, zr]
            marker.lifetime = BuiltinDuration(sec=0, nanosec=0)  # 常驻
            self._grasp_axes_pub.publish(marker)

    def _make_grasp_axes_marker(self, center, R_grasp, frame_id, marker_id=0):
        """构造抓取轴线 LINE_LIST Marker（用于加入 MarkerArray），不发布。"""
        if not _ROS_AVAILABLE or self._node is None:
            return None
        from geometry_msgs.msg import Point as GeoPoint
        from std_msgs.msg import ColorRGBA
        stamp = self._node.get_clock().now().to_msg()
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = frame_id
        marker.ns = "sam3_grasp_axes"
        marker.id = int(marker_id)
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose.position.x = float(center[0])
        marker.pose.position.y = float(center[1])
        marker.pose.position.z = float(center[2])
        qx, qy, qz, qw = rotation_matrix_to_quaternion(R_grasp)
        marker.pose.orientation.x = qx
        marker.pose.orientation.y = qy
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw
        marker.scale.x = 0.005
        axis_len = 0.1
        def p(x, y, z):
            pt = GeoPoint()
            pt.x = float(x)
            pt.y = float(y)
            pt.z = float(z)
            return pt
        marker.points = [p(0, 0, 0), p(axis_len, 0, 0), p(0, 0, 0), p(0, axis_len, 0), p(0, 0, 0), p(0, 0, axis_len)]
        marker.colors = [
            ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0), ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0),
            ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0), ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0),
            ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0), ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0),
        ]
        marker.lifetime = BuiltinDuration(sec=0, nanosec=0)
        return marker

    def remove_background(self, color_image, depth_image_m, clipping_dist):
        """基于深度距离移除背景，输入为 numpy 数组形式的彩色图和以米为单位的深度图。"""
        if color_image is None or depth_image_m is None:
            return None, None

        original_color_image = color_image.copy()
        bg_removed_color_image = color_image.copy()

        pixels_distance = depth_image_m
        background_mask = (pixels_distance <= 0) | (pixels_distance > clipping_dist)
        bg_removed_color_image[background_mask] = [0x99, 0x99, 0x99]

        return bg_removed_color_image, original_color_image

    def on_trackbar_change(self, value):
        """滑块回调函数，转换为米（value/100）"""
        self.depth_clipping_distance = value / 100.0

    def _enable_robot_joints(self):
        """使能所有关节（带超时）"""
        if self.robot is None:
            return False
        start_t = time.monotonic()
        while time.monotonic() - start_t < 10.0:
            if self.robot.enable(joint_index=255):
                return True
            time.sleep(0.01)
        return False

    def _switch_to_master_mode(self):
        """A：切换到主臂零力拖动模式"""
        if self.robot is None:
            print("[Robot] 未连接机械臂")
            return
        if self.is_master_mode:
            print("[Robot] 已处于主臂模式")
            return
        self.robot.disable(joint_index=255)
        time.sleep(0.2)
        self.robot.set_master_mode()
        time.sleep(1)
        self.is_master_mode = True
        print("[Robot] 已切换到主臂模式（零力拖动）")

    def _switch_to_normal_mode_and_record(self):
        """D：切换到普通模式并记录当前位姿，更新 T_result 与 recorded_j6_pose"""
        if self.robot is None:
            print("[Robot] 未连接机械臂")
            return
        if self.is_master_mode:
            self.robot.reset()
            time.sleep(0.5)
            self.robot.set_follower_mode()
            time.sleep(0.5)
            if not self._enable_robot_joints():
                print("[Robot] 使能失败")
                return
            self.robot.set_speed_percent(SPEED_PERCENT)
            self.robot.set_motion_mode(self.robot.OPTIONS.MOTION_MODE.P)
            self.is_master_mode = False
            print("[Robot] 已切换到普通模式")
        my_flange_pose_msg = self.robot.get_flange_pose()
        print("my_flange_pose_msg:", my_flange_pose_msg)
        if my_flange_pose_msg is None:
            raise RuntimeError("未收到法兰反馈，不能记录位姿")
        pose_to_homogeneous_matrix(my_flange_pose_msg.msg)
        self.recorded_j6_pose = list(my_flange_pose_msg.msg)
        save_pose_to_file(self.recorded_j6_pose)
        print("[Robot] 位姿已记录并保存，J6:", [round(p, 4) for p in self.recorded_j6_pose])
        T_j6 = pose_to_homogeneous_matrix(self.recorded_j6_pose)
        T_j6_to_camera = quat_pose_to_homogeneous_matrix(J6_TO_CAMERA)
        self.T_result = np.matmul(T_j6, T_j6_to_camera).astype(np.float32)
        print("[Robot] T_result 已更新（相机在基座系下）")

    def _move_to_home(self):
        """S：机械臂回零"""
        if self.robot is None:
            print("[Robot] 未连接机械臂")
            raise RuntimeError("动作前置条件不满足")
        if self.is_master_mode:
            print("[Robot] 主臂模式下无法回零，请先按 D 切换普通模式")
            raise RuntimeError("动作前置条件不满足")
        print("[Robot] 回零中...")
        self.robot.move_j([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        if not wait_for_joint_angles(self.robot, [0.0] * 6):
            raise RuntimeError("[Robot] 回零失败")
        print("[Robot] 回零完成")

    def _restore_recorded_pose(self):
        """X：复现记录的 J6 法兰位姿"""
        if self.robot is None:
            print("[Robot] 未连接机械臂")
            raise RuntimeError("动作前置条件不满足")
        if self.is_master_mode:
            print("[Robot] 主臂模式下无法复现，请先按 D 切换普通模式")
            raise RuntimeError("动作前置条件不满足")
        if self.recorded_j6_pose is None:
            print("[Robot] 未记录位姿，请先按 D 记录")
            raise RuntimeError("动作前置条件不满足")
        print("[Robot] 复现 J6 位姿...")
        pose_to_homogeneous_matrix(self.recorded_j6_pose)
        self.robot.move_p(self.recorded_j6_pose)
        if not wait_for_flange_pose(self.robot, self.recorded_j6_pose):
            raise RuntimeError("[Robot] 位姿复现失败")
        print("[Robot] 位姿复现完成")

    def _move_to_observation(self):
        """自动流程观察：有共享关节位姿时 move_j 到位，否则复现记录的法兰位姿"""
        if self.observation_joints is None:
            self._restore_recorded_pose()
            return
        if self.robot is None or self.is_master_mode:
            print("[Robot] 未连接机械臂或处于主臂模式")
            raise RuntimeError("动作前置条件不满足")
        print("[Robot] 移动到共享关节观察位姿...")
        self.robot.move_j(list(self.observation_joints))
        if not wait_for_joint_angles(self.robot, self.observation_joints):
            raise RuntimeError("[Robot] 观察位姿未到位")
        print("[Robot] 观察位姿到位")

    def _gripper_max(self):
        """Q：夹爪开到最大"""
        if self.end_effector is None:
            print("[Robot] 未连接夹爪")
            raise RuntimeError("动作前置条件不满足")
        try:
            self.end_effector.move_gripper(width=GRIPPER_MAX_WIDTH, force=GRIPPER_FORCE)
            time.sleep(1.0)
            print(f"[Robot] 夹爪已开到最大 ({GRIPPER_MAX_WIDTH*100}cm)")
        except Exception as e:
            raise RuntimeError(f"夹爪控制失败: {e}") from e

    def _gripper_min(self):
        """E：夹爪闭合到最小"""
        if self.end_effector is None:
            print("[Robot] 未连接夹爪")
            raise RuntimeError("动作前置条件不满足")
        try:
            self.end_effector.move_gripper(width=GRIPPER_MIN_WIDTH, force=GRIPPER_FORCE)
            time.sleep(1.0)
            print("[Robot] 夹爪已闭合")
        except Exception as e:
            raise RuntimeError(f"夹爪控制失败: {e}") from e

    def _compute_grasp_from_current_frame(self, original_color_image):
        """
        基于当前帧（original_color_image + self._latest_depth + self.last_masks）计算点云与抓取姿态。
        设置 self.best_grasp_T，发布 AABB/抓取 Marker；返回 (是否检测到有效目标, all_pts, all_cols)。
        """
        self.best_grasp_T = None
        self.best_grasp_snapshot = None
        snapshot = self.last_snapshot
        if (snapshot is None or self.last_masks is None or self.last_obj_ids is None
                or snapshot["captured_at"] < self._minimum_capture_time
                or time.monotonic() - snapshot["captured_at"] > 15.0):
            return False, [], []
        depth_m = snapshot["depth_m"]
        depth_raw = depth_m
        h_d, w_d = depth_m.shape
        color_rgb = snapshot["rgb"]
        fx, fy, cx, cy = snapshot["intrinsics"]
        T_camera = snapshot["T_camera"]
        if color_rgb.shape[:2] != depth_m.shape:
            return False, [], []
        best_grasp_score = -1.0
        best_grasp_T_cam = None
        all_pts = []
        all_cols = []
        aabb_markers = []
        grasp_markers = []
        for idx, mask_arr in enumerate(self.last_masks):
            if idx >= len(self.last_obj_ids):
                break
            mask = mask_arr
            if mask.shape != depth_raw.shape:
                continue
            mask = mask.astype(bool)
            valid = np.isfinite(depth_m) & (depth_m > 0.0) & (depth_m <= self.depth_clipping_distance) & mask
            ys, xs = np.where(valid)
            if ys.size == 0:
                continue
            z_cam = depth_m[ys, xs]
            x_cam = (
                (xs.astype(np.float32) - float(cx)) * z_cam / float(fx)
            )
            y_cam = (
                (ys.astype(np.float32) - float(cy)) * z_cam / float(fy)
            )
            pts_cam = np.stack([x_cam, y_cam, z_cam], axis=1)
            cols = color_rgb[ys, xs].astype(np.float32) / 255.0
            pcd_raw = o3d.geometry.PointCloud()
            pcd_raw.points = o3d.utility.Vector3dVector(pts_cam)
            pcd_raw.colors = o3d.utility.Vector3dVector(cols)
            pcd_down = pcd_raw.voxel_down_sample(voxel_size=0.005)
            if len(pcd_down.points) > 0:
                pcd_denoised, _ = pcd_down.remove_statistical_outlier(
                    nb_neighbors=20, std_ratio=2.0
                )
            else:
                pcd_denoised = pcd_raw
            pcd_show = pcd_denoised if len(pcd_denoised.points) > 0 else pcd_raw
            all_pts.append(np.asarray(pcd_show.points, dtype=np.float32))
            all_cols.append(np.asarray(pcd_show.colors, dtype=np.float32))
            if len(pcd_show.points) < 4:
                continue
            try:
                obb = pcd_show.get_oriented_bounding_box(robust=True)
            except RuntimeError:
                continue
            center_obb = obb.center
            R_obb = obb.R
            pts_for_grasp = np.asarray(pcd_show.points, dtype=np.float64)
            result = compute_grasp_from_pca_aabb(
                pts_for_grasp, gripper_max_opening=float(GRIPPER_MAX_WIDTH)
            )
            # 显式释放点云对象，帮助垃圾回收
            del pcd_raw
            del pcd_down
            del pcd_denoised
            del pcd_show
            if result is None:
                continue
            center, R_grasp = result
            R_grasp = align_grasp_x_toward_base(R_grasp, T_camera)
            T_grasp_cam = np.eye(4, dtype=np.float32)
            T_grasp_cam[:3, :3] = R_grasp
            T_grasp_cam[:3, 3] = center
            dist = np.linalg.norm(center)
            score = 1.0 / (1.0 + dist)
            if score > best_grasp_score:
                best_grasp_score = score
                best_grasp_T_cam = T_grasp_cam
            min_b = np.asarray(obb.get_min_bound(), dtype=np.float64)
            max_b = np.asarray(obb.get_max_bound(), dtype=np.float64)
            try:
                self._publish_aabb_marker(
                    min_b, max_b, R_obb, center_obb, CAMERA_OPTICAL_FRAME
                )
                self._publish_grasp_pose_markers(
                    center, R_grasp, CAMERA_OPTICAL_FRAME
                )
                if _ROS_AVAILABLE and getattr(self, "_marker_array_pub", None):
                    m_aabb = self._make_aabb_marker(
                        min_b, max_b, R_obb, center_obb,
                        CAMERA_OPTICAL_FRAME, len(aabb_markers)
                    )
                    m_grasp = self._make_grasp_axes_marker(
                        center, R_grasp, CAMERA_OPTICAL_FRAME,
                        len(aabb_markers) + len(grasp_markers)
                    )
                    if m_aabb is not None:
                        aabb_markers.append(m_aabb)
                    if m_grasp is not None:
                        grasp_markers.append(m_grasp)
            except Exception:
                pass
        if _ROS_AVAILABLE and getattr(self, "_marker_array_pub", None) and (aabb_markers or grasp_markers):
            arr = MarkerArray()
            arr.markers = aabb_markers + grasp_markers
            self._marker_array_pub.publish(arr)
        if best_grasp_T_cam is not None:
            T_grasp_cam_h = np.eye(4, dtype=np.float32)
            T_grasp_cam_h[:3, :3] = best_grasp_T_cam[:3, :3]
            T_grasp_cam_h[:3, 3] = best_grasp_T_cam[:3, 3]
            T_grasp_base = (T_camera @ T_grasp_cam_h).astype(np.float32)
            self.best_grasp_T = T_grasp_base
            self.best_grasp_snapshot = snapshot
            print(
                "[GRASP] 选中的最佳抓取姿态（基座坐标系下 4x4 齐次矩阵）:\n",
                self.best_grasp_T,
            )
        else:
            self.best_grasp_T = None
        # 显式清理大数组，帮助释放内存
        del depth_raw
        del depth_m
        return self.best_grasp_T is not None, all_pts, all_cols

    def _do_grasp_move(self):
        """执行 g 功能：下发当前最佳抓取姿态并等待机械臂到达。"""
        if self.robot is None:
            print("[GRASP] 未连接机械臂，无法下发抓取姿态")
            raise RuntimeError("动作前置条件不满足")
        if self.best_grasp_T is None:
            print("[GRASP] 无抓取姿态，请先执行 p 计算")
            raise RuntimeError("动作前置条件不满足")
        if self.is_master_mode:
            raise RuntimeError("示教模式下不能执行抓取")
        snapshot = self.best_grasp_snapshot
        if snapshot is None or time.monotonic() - snapshot["captured_at"] > 15.0:
            raise RuntimeError("抓取观测已过期")
        actual = self.robot.get_flange_pose()
        if actual is None:
            raise RuntimeError("缺少当前法兰反馈")
        T_camera = pose_to_homogeneous_matrix(actual.msg) @ self._T_j6_to_camera
        position_error, rotation_error = flange_pose_error(
            homogeneous_to_pose(snapshot["T_camera"]), homogeneous_to_pose(T_camera))
        if position_error > 0.01 or rotation_error > np.deg2rad(5):
            raise RuntimeError("机械臂已偏离抓取观测位姿，请重新识别")
        T_tcp = self.best_grasp_T.copy()
        if not np.isfinite(T_tcp).all():
            raise RuntimeError("[GRASP] 抓取位姿含无效数值，拒绝下发")
        self.best_grasp_T = T_tcp
        T_tcp_to_flange = np.linalg.inv(pose_to_homogeneous_matrix(TCP_OFFSET))
        T_flange = (T_tcp @ T_tcp_to_flange).astype(np.float32)
        pose_flange = homogeneous_to_pose(T_flange)
        print("[GRASP] 下发抓取姿态（法兰位姿）:", [round(p, 4) for p in pose_flange])
        self.robot.move_p(pose_flange)
        if not wait_for_flange_pose(self.robot, pose_flange):
            raise RuntimeError("[GRASP] 机械臂未到达抓取位姿，中止后续动作")
        print("[GRASP] 机械臂已到达目标位姿")

    def _advance_auto(self, original_color_image):
        now = time.monotonic()
        sam_ready = (
            self.last_masks is not None
            and self.last_obj_ids is not None
            and self.fx is not None
            and (self._use_direct_rs or self._latest_depth is not None)
        )
        if self._auto_state == 0:
            if sam_ready:
                print("[Auto] SAM3 已就绪，移动到观察位姿")
                self._move_to_observation()
                self._minimum_capture_time = time.monotonic()
                self.last_snapshot = self.last_masks = self.last_obj_ids = None
                self._auto_state_ts = time.monotonic()
                self._auto_state = 1
        elif self._auto_state == 1:
            if now - self._auto_state_ts >= 2.0:
                print("[Auto] 执行 q（夹爪开）")
                self._gripper_max()
                self._auto_state_ts = time.monotonic()
                self._auto_state = 2
        elif self._auto_state == 2:
            if now - self._auto_state_ts >= 1.0:
                self._auto_p_retries = 0
                self._auto_state = 3
        elif self._auto_state == 3:
            if self.last_snapshot is None or self.last_snapshot["id"] == self._last_attempt_id:
                return
            self._last_attempt_id = self.last_snapshot["id"]
            found, all_pts, all_cols = self._compute_grasp_from_current_frame(
                original_color_image
            )
            if found:
                if (
                    self._pcd_pub is not None
                    and len(all_pts) > 0
                    and len(all_cols) > 0
                ):
                    pts_cat = np.concatenate(all_pts, axis=0)
                    cols_cat = np.concatenate(all_cols, axis=0)
                    stamp = self._node.get_clock().now().to_msg()
                    msg = make_pointcloud2(
                        pts_cat, cols_cat, CAMERA_OPTICAL_FRAME, stamp
                    )
                    if msg is not None:
                        self._pcd_pub.publish(msg)
                print("[Auto] p 检测到有效目标，延迟 2s 后执行 g")
                self._auto_state_ts = time.monotonic()
                self._auto_state = 4
            else:
                self._auto_p_retries += 1
                if self._auto_p_retries >= 10:
                    print("[Auto] p 连续 10 次无有效目标，准备回零后退出")
                    self._auto_state_ts = time.monotonic()
                    self._auto_state = 10
        elif self._auto_state == 4:
            if now - self._auto_state_ts >= 2.0:
                print("[Auto] 执行 g（下发抓取）")
                self._do_grasp_move()
                self._auto_state_ts = time.monotonic()
                self._auto_state = 5
        elif self._auto_state == 5:
            if now - self._auto_state_ts >= 2.0:
                print("[Auto] 执行 e（夹爪合）")
                self._gripper_min()
                self._auto_state_ts = time.monotonic()
                self._auto_state = 6
        elif self._auto_state == 6:
            if now - self._auto_state_ts >= 1.0:
                print("[Auto] 执行 s（回零）")
                self._move_to_home()
                self._auto_state_ts = time.monotonic()
                self._auto_state = 8
        elif self._auto_state == 7:
            if now - self._auto_state_ts >= 2.0:
                print("[Auto] 执行 s（回零）")
                self._move_to_home()
                self._auto_state_ts = time.monotonic()
                self._auto_state = 8
        elif self._auto_state == 8:
            if now - self._auto_state_ts >= 2.0:
                self.workflow_completed = True
                print("[Auto] 动作流程完成；尚未验证物体抓取成功")
                self.running = False
                return
        elif self._auto_state == 10:
            # SAM3 连续10次无有效目标，执行回零后退出
            if now - self._auto_state_ts >= 0.5:
                print("[Auto] 执行 s（回零）")
                self._move_to_home()
                self._auto_state_ts = time.monotonic()
                self._auto_state = 11
        elif self._auto_state == 11:
            if now - self._auto_state_ts >= 3.0:
                print("[Auto] 回零完成，退出程序")
                raise RuntimeError("连续 10 个识别结果无有效目标")
        if self._auto_state != getattr(self, "_previous_auto_state", None):
            self._last_progress = time.monotonic()
            self._previous_auto_state = self._auto_state

    def run(self):
        """主运行函数：RealSense 采集 + SAM3 实时推理"""
        try:
            self.running = True
            if self.auto_mode and (self.robot is None or self.end_effector is None
                                   or (self.recorded_j6_pose is None and self.observation_joints is None)):
                raise RuntimeError("自动抓取需要机械臂、夹爪和有效观察位姿")

            with torch.no_grad():
                while self.running:
                    self.frame_counter += 1
                    if self.auto_mode and time.monotonic() - self._last_progress > 120.0:
                        raise TimeoutError("相机/SAM/自动流程等待超时")
                    if hasattr(self, "sam_proc") and not self.sam_proc.is_alive():
                        raise RuntimeError("SAM 子进程已退出")
                    if not self.headless and cv2.getWindowProperty(self.window_name, cv2.WND_PROP_VISIBLE) < 1:
                        break
                    # 有机械臂且非主臂模式时，用当前 J6 位姿更新 T_result（相机在基座系下）
                    if self.robot is not None and not self.is_master_mode:
                        fp = self.robot.get_flange_pose()
                        if fp is None and self.auto_mode:
                            raise RuntimeError("自动流程缺少法兰反馈")
                        if fp is not None and len(fp.msg) == 6:
                            T_j6 = pose_to_homogeneous_matrix(fp.msg)
                            self.T_result = (T_j6 @ self._T_j6_to_camera).astype(np.float32)
                    if _ROS_AVAILABLE and self._node is not None:
                        rclpy.spin_once(self._node, timeout_sec=0)
                    self._publish_tf()

                    # 获取摄像头帧：优先 ROS，回退到 pyrealsense2 直连
                    if self._use_direct_rs and self._rs_pipeline is not None:
                        try:
                            frames = self._rs_pipeline.wait_for_frames()
                            aligned_frames = self._rs_align.process(frames)
                            color_frame = aligned_frames.get_color_frame()
                            depth_frame = aligned_frames.get_depth_frame()
                            if not color_frame or not depth_frame:
                                continue
                            color_image = np.asanyarray(color_frame.get_data())
                            depth_raw = np.asanyarray(depth_frame.get_data())
                            self._latest_depth = depth_raw
                            captured_at = time.monotonic()
                            source_id = color_frame.get_frame_number()
                        except Exception as e:
                            print(f"[Direct RS] 获取帧失败: {e}")
                            continue
                    else:
                        # 等待 ROS 相机话题（颜色图 + 对齐深度图）准备就绪
                        if self._latest_color is None or self._latest_depth is None:
                            continue
                        if (self._color_stamp is None or self._depth_stamp is None
                                or abs(self._color_stamp - self._depth_stamp) > 0.02
                                or time.monotonic() - min(self._color_received, self._depth_received) > 1.0):
                            continue
                        color_image = self._latest_color.copy()
                        depth_raw = self._latest_depth.copy()
                        captured_at = min(self._color_received, self._depth_received)
                        source_id = (self._color_stamp, self._depth_stamp)

                    # 相机内参应从 CameraInfo 话题获取，若尚未获取则暂不处理
                    if (
                        self.fx is None
                        or self.fy is None
                        or self.cx is None
                        or self.cy is None
                    ):
                        continue

                    # depth_raw: uint16, 单位取决于来源 -> 转为 m
                    depth_scale = self._depth_scale_direct if self._use_direct_rs else self._depth_scale_ros
                    depth_m = depth_raw.astype(np.float32) * float(depth_scale)

                    color_image_bg_removed, original_color_image = self.remove_background(
                        color_image,
                        depth_m,
                        self.depth_clipping_distance,
                    )

                    # 可视化深度伪彩色图
                    depth_norm = depth_m / max(self.depth_clipping_distance, 1e-3)
                    depth_norm = np.clip(depth_norm, 0.0, 1.0)
                    depth_colormap = cv2.applyColorMap(
                        (depth_norm * 255.0).astype(np.uint8), cv2.COLORMAP_JET
                    )

                    h, w = color_image_bg_removed.shape[:2]
                    pip_w, pip_h = int(w / 5), int(h / 5)
                    margin = int(max(w, h) / 25)

                    # ===== SAM3 实时推理（通过子进程）=====
                    rgb_for_sam = cv2.cvtColor(original_color_image, cv2.COLOR_BGR2RGB)

                    # 往子进程发送当前帧（队列满则丢弃旧帧，避免阻塞和内存堆积）
                    try:
                        self.sam_input_q.put_nowait({
                            "rgb": rgb_for_sam.copy(), "depth_m": depth_m.copy(),
                            "T_camera": self.T_result.copy(),
                            "intrinsics": (self.fx, self.fy, self.cx, self.cy),
                            "captured_at": captured_at, "id": source_id,
                        })
                    except queue.Full:
                        pass

                    # 尝试从子进程获取最新的分割结果与掩码（如无新结果则继续使用上一帧）
                    try:
                        while True:
                            data = self.sam_output_q.get_nowait()
                            if data["prompt"] != self.text_prompt or data["snapshot"]["captured_at"] < self._minimum_capture_time:
                                continue
                            self.last_snapshot = data["snapshot"]
                            self.last_overlay_bgr = cv2.cvtColor(
                                data["overlay"], cv2.COLOR_RGB2BGR
                            )
                            self.last_masks = data.get("masks", None)
                            self.last_obj_ids = data.get("ids", None)
                    except queue.Empty:
                        pass

                    # ===== 组合画面 =====
                    # 主画面：优先显示 SAM3 分割结果，没有时显示去背景的彩色图
                    if self.last_overlay_bgr is not None:
                        final_display_image = self.last_overlay_bgr.copy()
                    else:
                        final_display_image = color_image_bg_removed.copy()

                    # 原始 RGB 画中画（右下角）
                    rgb_pip = cv2.resize(original_color_image, (pip_w, pip_h))
                    rgb_pip_x = w - pip_w - margin
                    rgb_pip_y = h - pip_h - margin
                    final_display_image[
                        rgb_pip_y : rgb_pip_y + pip_h,
                        rgb_pip_x : rgb_pip_x + pip_w,
                    ] = rgb_pip

                    # 文字提示
                    cv2.putText(
                        final_display_image,
                        f"Depth Clip: {self.depth_clipping_distance:.2f}m",
                        (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        1,
                        (0, 255, 0),
                        2,
                    )
                    cv2.putText(
                        final_display_image,
                        f"SAM3 Text Prompt: '{self.text_prompt}'",
                        (10, 65),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (0, 255, 255),
                        2,
                    )
                    cv2.putText(
                        final_display_image,
                        "RGB",
                        (rgb_pip_x + 5, rgb_pip_y + 20),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (255, 255, 255),
                        1,
                    )

                    if not self.headless:
                        cv2.imshow(self.window_name, final_display_image)

                    if self.auto_mode:
                        self._advance_auto(original_color_image)
                        if not self.running:
                            break
                    key = -1 if self.headless else cv2.waitKey(1)
                    if key & 0xFF == 27:  # ESC 退出
                        break
                    key_lower = (key & 0xFF) | 0x20 if key >= 0 else -1  # 小写便于不区分大小写
                    if key_lower == ord("a"):
                        self._switch_to_master_mode()
                    elif key_lower == ord("d"):
                        self._switch_to_normal_mode_and_record()
                    elif key_lower == ord("s"):
                        self._move_to_home()
                    elif key_lower == ord("x"):
                        self._restore_recorded_pose()
                    elif key_lower == ord("o"):
                        if self.observation_joints is None:
                            print("[Robot] 未加载共享观察位姿，请用 --observation shared 启动")
                        else:
                            self._move_to_observation()
                    elif key_lower == ord("q"):
                        self._gripper_max()
                    elif key_lower == ord("e"):
                        self._gripper_min()
                    # 按 'p' 键：基于当前帧计算点云 + AABB + 抓取姿态，并通过 ROS (RViz) 可视化
                    if (
                        key & 0xFF == ord("p")
                        and self.last_masks is not None
                        and self.last_obj_ids is not None
                        and self.fx is not None
                        and self.fy is not None
                    ):
                        if self._latest_depth is None:
                            print("[PCD] 当前无有效深度帧，无法生成点云")
                            continue
                        found, all_pts, all_cols = self._compute_grasp_from_current_frame(
                            original_color_image
                        )
                        if (
                            self._pcd_pub is not None
                            and len(all_pts) > 0
                            and len(all_cols) > 0
                        ):
                            pts_cat = np.concatenate(all_pts, axis=0)
                            cols_cat = np.concatenate(all_cols, axis=0)
                            stamp = self._node.get_clock().now().to_msg()
                            msg = make_pointcloud2(
                                pts_cat, cols_cat, CAMERA_OPTICAL_FRAME, stamp
                            )
                            if msg is not None:
                                self._pcd_pub.publish(msg)
                    # 按 't' 键：在终端输入新的文本提示词
                    if key & 0xFF == ord("t"):
                        try:
                            new_prompt = input(
                                "\n请输入新的 SAM3 文本提示（回车确认，留空则忽略）："
                            ).strip()
                        except EOFError:
                            new_prompt = ""
                        if new_prompt:
                            self.text_prompt = new_prompt
                            self.last_snapshot = self.last_masks = self.last_obj_ids = None
                            self.best_grasp_T = None
                            self._minimum_capture_time = time.monotonic()
                            # 将新提示传递给 SAM 子进程
                            try:
                                self.prompt_q.put_nowait(new_prompt)
                            except queue.Full:
                                # 丢弃旧的，只保留最新
                                try:
                                    while True:
                                        self.prompt_q.get_nowait()
                                except queue.Empty:
                                    pass
                                self.prompt_q.put_nowait(new_prompt)
                            print(f"[Main] 已更新文本提示: '{self.text_prompt}'")

                    # 按 'g' 键：下发当前选中的最佳抓取姿态，控制机械臂 TCP 到达
                    if key & 0xFF == ord("g"):
                        self._do_grasp_move()

        except Exception as e:
            print(f"Error: {e}")
            import traceback

            traceback.print_exc()
            raise
        finally:
            self.stop()
        if self.auto_mode and not self.workflow_completed:
            raise RuntimeError("自动流程未完成")

    def stop(self):
        """停止并释放资源"""
        self.running = False
        try:
            if hasattr(self, "pipeline") and self.pipeline is not None:
                self.pipeline.stop()
        except Exception:
            pass
        try:
            if hasattr(self, "_rs_pipeline") and self._rs_pipeline is not None:
                self._rs_pipeline.stop()
                self._rs_pipeline = None
        except Exception:
            pass
        if not self.headless:
            cv2.destroyAllWindows()
        print("RealSense pipeline stopped, resources released")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="RealSense + SAM3 实时分割（SAM 在子进程 GPU 上运行），可选机械臂控制"
    )
    parser.add_argument(
        "--prompt",
        type=str,
        default="red cube",
        help="SAM3 文本提示，例如 'person', 'hand', 'chair' 等",
    )
    parser.add_argument(
        "--auto",
        action="store_true",
        help="自动化运行：X→q→p(最多10次)→g→e→s 后退出",
    )
    parser.add_argument(
        "--no-camera-launch",
        action="store_true",
        help="不自动拉起 RealSense ROS 节点（已手动启动时使用）",
    )
    parser.add_argument(
        "--observation",
        choices=("recorded", "shared"),
        default="recorded",
        help="自动观察位姿：recorded=recorded_j6_pose.json 法兰位姿；"
             "shared=dog_arm/observation_poses.json 的 grab 关节角（需 execution_ready=true）",
    )
    parser.add_argument(
        "--allow-unvalidated",
        action="store_true",
        help="仅交互模式：shared 观察位姿跳过 execution_ready 检查，用于人工逐步实机验证",
    )
    args = parser.parse_args()

    camera_proc = node = sam_proc = robot = end_effector = rs_align = None
    queues = []
    ros_initialized = False
    completed = False

    def handle_signal(signum, frame):
        raise SystemExit(128 + signum)

    old_handlers = {sig: signal.signal(sig, handle_signal)
                    for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        if not args.prompt.strip():
            raise ValueError("提示词不能为空")
        if args.allow_unvalidated and (args.auto or args.observation != "shared"):
            raise ValueError("--allow-unvalidated 仅用于不带 --auto 的 --observation shared")
        observation_joints = None
        if args.observation == "shared":
            observation_joints = load_shared_grab_observation(
                require_ready=not args.allow_unvalidated)
            if args.allow_unvalidated:
                print("[Robot] 警告：共享观察位姿未经实机验证，仅按 O 键人工逐步执行")
        elif args.auto:
            with open(POSE_SAVE_FILE, encoding="utf-8") as pose_file:
                pose_to_homogeneous_matrix(json.load(pose_file))
        if _ROS_AVAILABLE:
            if not args.no_camera_launch:
                camera_proc = start_camera_launch()
                if camera_proc is None:
                    raise RuntimeError("ROS 相机启动失败")
            rclpy.init(args=None)
            ros_initialized = True
            node = Node("realsense_sam")
            tf_broadcaster = TransformBroadcaster(node)
        else:
            tf_broadcaster = None
            print("[Camera] 使用 pyrealsense2 直连")
        mp.set_start_method("spawn", force=True)
        sam_input_q, sam_output_q, prompt_q = (mp.Queue(maxsize=2) for _ in range(3))
        queues = [sam_input_q, sam_output_q, prompt_q]
        sam_proc = mp.Process(target=sam_worker,
                             args=(sam_input_q, sam_output_q, prompt_q, args.prompt),
                             daemon=True)
        sam_proc.start()
        robot, end_effector = init_robot_and_gripper()
        if args.auto and (robot is None or end_effector is None):
            raise RuntimeError("机械臂初始化失败")
        rs_align = RealSenseAlignAdvanced(
            text_prompt=args.prompt, sam_input_q=sam_input_q,
            sam_output_q=sam_output_q, prompt_q=prompt_q,
            robot=robot, end_effector=end_effector, node=node,
            tf_broadcaster=tf_broadcaster, auto_mode=args.auto,
            observation_joints=observation_joints)
        rs_align.sam_proc = sam_proc
        rs_align.run()
        completed = rs_align.workflow_completed
    finally:
        # Repeated signals must not interrupt the bounded cleanup below.
        for sig in old_handlers:
            signal.signal(sig, signal.SIG_IGN)
        safe_shutdown_robot(robot, end_effector, completed=completed)
        if rs_align is not None:
            rs_align.stop()
        stop_camera_launch(camera_proc)
        if sam_proc is not None and sam_proc.pid is not None:
            try:
                sam_input_q.put_nowait(None)
            except queue.Full:
                pass
            sam_proc.join(timeout=3)
            if sam_proc.is_alive():
                sam_proc.terminate()
                sam_proc.join(timeout=3)
            if sam_proc.is_alive():
                sam_proc.kill()
                sam_proc.join(timeout=2)
        for q in queues:
            q.cancel_join_thread()
            q.close()
        if node is not None:
            node.destroy_node()
        if ros_initialized:
            rclpy.shutdown()
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
