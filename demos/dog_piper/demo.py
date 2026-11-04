"""Kinematic dog/PiPER observation demo. Never connects to robot hardware."""
from __future__ import annotations

import argparse
import io
import os
import json
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml
from yourdfpy import URDF

ASSETS = Path(__file__).resolve().parents[2] / 'assets/dog_piper'
DEFAULT_URDF = Path(os.environ.get('DOG_PIPER_URDF', str(ASSETS / 'urdf/dog_piper.urdf' if ASSETS.is_dir() else Path('/home/dell/Downloads/狗臂/urdf/dog_piper.urdf'))))
DEFAULT_POSES = Path(os.environ.get('DOG_PIPER_POSES', str(ASSETS / 'base.yaml' if ASSETS.is_dir() else Path('/home/dell/Github/rl_sar/policy/0315/base.yaml'))))
DURATION = 22.0
PROFILE_PATH = Path(__file__).resolve().parents[2] / 'skills/dog_arm/observation_poses.json'
PROFILES = json.loads(PROFILE_PATH.read_text())
GRAB_DEGREES = np.array(PROFILES['grab']['joint_degrees'], dtype=float)
PLACE_DEGREES = np.array(PROFILES['place']['joint_degrees'], dtype=float)


def dog_mode(t: float) -> str:
    if t < 10:
        return '阻尼趴卧（参考几何）'
    if t < 14:
        return '退出阻尼 → 受控起身'
    return '站立位置保持'



def sample(t: float, lying: dict, standing: dict) -> tuple[dict, str]:
    """Return named joints and phase for a clamped, non-looping timeline."""
    if not np.isfinite(t):
        raise ValueError('Timeline must be finite')
    t = float(np.clip(t, 0, DURATION))
    smooth = lambda u: (u * u * (3 - 2 * u))
    blend = smooth(float(np.clip((t - 10) / 4, 0, 1)))
    cfg = {n: (1 - blend) * q + blend * standing[n] for n, q in lying.items()}
    home = np.zeros(6)
    grab_raised = GRAB_DEGREES.copy(); grab_raised[0] = 0
    place_raised = PLACE_DEGREES.copy(); place_raised[0] = 0
    if t < 2:
        arm, phase = home, '01 · 机械臂 0 位'
    elif t < 4:
        u = smooth((t - 2) / 2); arm = (1 - u) * home + u * grab_raised
        phase = '02 · 抓取前先抬臂 / J1 保持 0°'
    elif t < 6:
        u = smooth((t - 4) / 2); arm = (1 - u) * grab_raised + u * GRAB_DEGREES
        phase = '03 · J1 转到抓取侧 −90°'
    elif t < 8:
        arm, phase = GRAB_DEGREES, '04 · 抓取观察'
    elif t < 10:
        u = smooth((t - 8) / 2); arm = (1 - u) * GRAB_DEGREES + u * home
        phase = '05 · 回零位'
    elif t < 14:
        arm, phase = home, '06 · 机器狗受控起身'
    elif t < 16:
        u = smooth((t - 14) / 2); arm = (1 - u) * home + u * place_raised
        phase = '07 · 放置前先抬臂 / J1 保持 0°'
    elif t < 18:
        u = smooth((t - 16) / 2); arm = (1 - u) * place_raised + u * PLACE_DEGREES
        phase = '08 · J1 转到放置侧 +90°'
    elif t < 20:
        arm, phase = PLACE_DEGREES, '09 · 放置观察'
    else:
        u = smooth((t - 20) / 2); arm = (1 - u) * PLACE_DEGREES + u * home
        phase = '10 · 回零位'
    cfg.update(dict(zip(PROFILES['joint_names'], np.deg2rad(arm))))
    cfg['piper_gripper'] = 0.04
    return cfg, phase


def validate(cfg: dict, model: URDF) -> None:
    for name, value in cfg.items():
        if name not in model.joint_map:
            raise ValueError(f'Missing joint: {name}')
        if not np.isfinite(value):
            raise ValueError(f'Nonfinite joint: {name}')
        joint = model.joint_map[name]
        if joint.type != 'continuous' and joint.limit is not None:
            lo, hi = joint.limit.lower, joint.limit.upper
            if (lo is not None and value < lo - 1e-7) or (hi is not None and value > hi + 1e-7):
                raise ValueError(f'{name}: {value:.5f} outside [{lo}, {hi}]')


def load_model(urdf_path: Path, pose_path: Path):
    tree = ET.parse(urdf_path)
    missing = {m.get('filename') for m in tree.findall('.//mesh')
               if not (urdf_path.parent / m.get('filename')).is_file()}
    if missing:
        raise ValueError(f'Missing meshes: {sorted(missing)}')
    # The floating world root is positioned by the viewer, not an actuated DOF.
    # Change only the in-memory copy; preserve the user's source URDF.
    for joint in tree.findall('joint'):
        if joint.get('type') == 'floating':
            joint.set('type', 'fixed')
    model = URDF.load(io.BytesIO(ET.tostring(tree.getroot())),
                      mesh_dir=str(urdf_path.parent), load_collision_meshes=False)
    # BaseLoader preserves the zero-prefixed robot ID (YAML 1.1 treats it as octal).
    data = yaml.load(pose_path.read_text(), Loader=yaml.BaseLoader)
    settings = data['0315']
    names = settings['joint_names']
    if len(set(names)) != len(names):
        raise ValueError('Duplicate dog joint names')
    poses = []
    for key in ('lie_down_pos', 'default_dof_pos'):
        if len(settings[key]) != len(names):
            raise ValueError(f'{key}: mismatched joint count')
        cfg = dict(zip(names, map(float, settings[key])))
        validate(cfg, model)
        poses.append(cfg)
    validate(sample(0, *poses)[0], model)
    return model, *poses


def floor_height(model: URDF) -> float:
    """Ground full visual geometry using cached per-mesh convex hull vertices."""
    if not hasattr(model, '_demo_hulls'):
        model._demo_hulls = {}
        for name, mesh in model.scene.geometry.items():
            # Convex hull vertices preserve extrema under any rigid transform.
            try:
                with np.errstate(divide='ignore', invalid='ignore'):
                    vertices = mesh.convex_hull.vertices
            except Exception:
                vertices = mesh.vertices
            model._demo_hulls[name] = vertices
    lowest = np.inf
    for node in model.scene.graph.nodes_geometry:
        matrix, geometry = model.scene.graph[node]
        points = model._demo_hulls[geometry]
        lowest = min(lowest, float(np.min(points @ matrix[2, :3] + matrix[2, 3])))
    if not np.isfinite(lowest):
        raise ValueError('No finite visual geometry bounds')
    return -lowest


def check(model, lying, standing):
    from scipy.spatial.transform import Rotation
    reference = PROFILES['grab']['reference']
    model.update_cfg(dict(zip(PROFILES['joint_names'], np.deg2rad(reference['ik_joint_degrees']))))
    transform = model.get_transform('piper_flange_link', 'piper_base_link')
    target = reference['pose_xyz_rpy']
    position_error = float(np.linalg.norm(transform[:3, 3] - target[:3]))
    rotation_error = float(Rotation.from_matrix(
        Rotation.from_euler('xyz', target[3:]).as_matrix().T @ transform[:3, :3]).magnitude())
    assert position_error < 1e-6 and rotation_error < 1e-6, 'Original grab pose IK mismatch'
    for t in np.linspace(0, DURATION, 221):
        cfg, _ = sample(t, lying, standing)
        validate(cfg, model)
        model.update_cfg(cfg)
        assert np.isfinite(floor_height(model))
    for t, expected, dog in [(0, 0, lying), (7, -90, lying), (14, 0, standing), (19, 90, standing), (22, 0, standing)]:
        cfg, _ = sample(t, lying, standing)
        assert np.isclose(np.rad2deg(cfg['piper_joint1']), expected)
        assert all(np.isclose(cfg[n], q) for n, q in dog.items())
    sides = []
    for t in (7, 19):
        model.update_cfg(sample(t, lying, standing)[0])
        sides.append(model.get_transform('piper_flange_link', 'Base_link')[:3, 3].tolist())
    assert sides[0][1] * sides[1][1] < 0, 'Observation endpoints must be on opposite sides'
    print(json.dumps({'status': 'PASS', 'samples': 221, 'duration_s': DURATION,
                      'visual_geometries': len(model.scene.geometry),
                      'flange_xyz_in_dog_m': sides, 'grab_joint_degrees': GRAB_DEGREES.tolist(), 'place_joint_degrees': PLACE_DEGREES.tolist(),
                      'original_grab_fk_position_error_m': position_error,
                      'original_grab_fk_rotation_error_rad': rotation_error, 'hardware_connected': False}, ensure_ascii=False, indent=2))


def serve(model, lying, standing, port, pose_path=DEFAULT_POSES):
    import viser
    from viser.extras import ViserUrdf

    server = viser.ViserServer(host='127.0.0.1', port=port, label='载臂狗 · 两侧观察动作')
    server.gui.configure_theme(titlebar_content=None, control_layout='floating', dark_mode=True)
    server.scene.set_up_direction('+z')
    root = server.scene.add_frame('/robot', show_axes=False)
    viewer = ViserUrdf(server, model, root_node_name='/robot')
    server.scene.add_grid('/ground', width=4, height=4, cell_size=0.1, section_size=0.5,
                          plane='xy')
    server.scene.add_label('/front', '狗头方向 +X', position=(0.7, 0, 0.08))
    # Derive actual side labels from the model, rather than assuming arm orientation.
    for t, key, label, color in [(7, 'grab', '抓取观察侧 · J1 −90°', (61, 211, 182)),
                                 (19, 'place', '放置观察侧 · J1 +90°', (255, 184, 76))]:
        model.update_cfg(sample(t, lying, standing)[0])
        p = model.get_transform('piper_flange_link', 'Base_link')[:3, 3]
        sign = np.sign(p[1])
        server.scene.add_label(f'/{key}/label', label, position=(0, sign * 0.8, 0.12))
        server.scene.add_icosphere(f'/{key}/marker', radius=0.035, color=color,
                                   position=(0, sign * 0.6, 0.035))
    server.gui.add_markdown('## 载臂狗 · 观察动作\n0 位 → 抬臂转向抓取 → 回零起身 → 抬臂转向放置 → 回零\n\n**运动学演示 · 无实机连接**')
    phase = server.gui.add_markdown('加载模型…')
    control = server.gui.add_markdown('')
    settings = yaml.load(pose_path.read_text(), Loader=yaml.BaseLoader)['0315']
    passive_kd = float(settings['passive_kd'])
    playing = server.gui.add_checkbox('播放', initial_value=False)
    replay = server.gui.add_button('从头播放')
    seek = server.gui.add_slider('进度 / 秒', min=0, max=DURATION, step=0.05, initial_value=0)
    speed = server.gui.add_dropdown('播放速度', options=('0.5×', '1×', '2×'), initial_value='1×')
    with server.gui.add_folder('姿势与说明', expand_by_default=False):
        server.gui.add_markdown('俯视：顺时针为负，逆时针为正。\n\n机械臂从六轴 0 位出发；每侧先保持 J1=0° 抬臂，再转 J1 到 −90° 或 +90°。\n\n'
            '抓取 J2–J6 从 grab_skill 原始法兰观察位姿求解，J5≈58.92°；放置保持原演示候选。夹爪演示参数 0.04 m。\n\n'
            '阻尼不锁定腿部角度：趴下几何仅用 lie_down_pos 参考，未模拟重力沉降。实机须先趴下支撑，再进入阻尼并等待稳定。地面高度按网格最低点调整。\n\n'
            '侧向标记只表示作业方向，不代表可达范围。未验证碰撞、稳定性或实际抓放。')
    views = server.gui.add_dropdown('视角', options=('斜侧视角', '俯视', '正面'), initial_value='斜侧视角')

    def set_camera(client):
        positions = {'斜侧视角': (1.25, 1.4, 1.05), '俯视': (0.01, 0, 2.6), '正面': (2.3, 0, 0.9)}
        client.camera.position = positions[views.value]
        client.camera.look_at = (0, 0, 0.35)
        client.camera.up_direction = (1, 0, 0) if views.value == '俯视' else (0, 0, 1)

    @server.on_client_connect
    def connected(client):
        set_camera(client)

    @views.on_update
    def change_view(_):
        for client in server.get_clients().values():
            set_camera(client)

    @replay.on_click
    def restart(_):
        seek.value = 0
        playing.value = True

    previous_t = None
    last = time.monotonic()
    while True:
        now = time.monotonic()
        dt, last = min(now - last, 0.1), now
        t = seek.value
        if playing.value:
            t = min(DURATION, t + dt * float(speed.value[:-1]))
            seek.value = t
            if t >= DURATION:
                playing.value = False
        if previous_t != t:
            cfg, title = sample(t, lying, standing)
            with server.atomic():
                viewer.update_cfg(cfg)
                root.position = (0, 0, floor_height(model))
                control.content = f'**狗模式：{dog_mode(t)}**' + (f'\n\nKp=0 · Kd={passive_kd:g}（流程要求，非物理仿真）' if t < 10 else '')
                phase.content = f'### {title}\n**J1 = {np.rad2deg(cfg["piper_joint1"]):+.1f}°** · {t:.1f} / {DURATION:.0f} s'
            previous_t = t
        time.sleep(1 / 30)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, default=DEFAULT_URDF)
    parser.add_argument('--poses', type=Path, default=DEFAULT_POSES)
    parser.add_argument('--port', type=int, default=8093)
    parser.add_argument('--check', action='store_true', help='Validate without starting a server')
    args = parser.parse_args()
    model, lying, standing = load_model(args.urdf.resolve(), args.poses.resolve())
    if args.check:
        check(model, lying, standing)
    else:
        serve(model, lying, standing, args.port, args.poses)


if __name__ == '__main__':
    main()
