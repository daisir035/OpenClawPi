"""Run the recorded skill sequence in MuJoCo with a dynamic cube and free robot base.

The camera input is replaced by known scene poses. Robot joint targets are taken
from the separately validated skill trajectory; MuJoCo resolves contacts and
object motion independently.
"""
from __future__ import annotations

import argparse
import json
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from demo import DEFAULT_POSES, DEFAULT_URDF, load_model, floor_height

DT = .001
ARM = [f'piper_joint{i}' for i in range(1, 7)]
FINGERS = ['piper_gripper_joint1', 'piper_gripper_joint2']


def pose(position, xyzw):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
    result[:3, 3] = position
    return result


def make_model():
    urdf = ET.parse(DEFAULT_URDF).getroot()
    for node in list(urdf):
        if (node.tag == 'link' and node.get('name') in ('world', 'piper_gripper_link')
                or node.tag == 'joint' and node.get('name') in ('floating_base', 'piper_gripper')):
            urdf.remove(node)
    for link in urdf.findall('link'):
        for visual in link.findall('visual'):
            link.remove(visual)
    assets = {}
    for mesh in urdf.findall('.//mesh'):
        source = (DEFAULT_URDF.parent / mesh.get('filename')).resolve()
        name = source.name.lower()
        assets[name] = source.read_bytes()
        mesh.set('filename', name)
    converted = mujoco.MjModel.from_xml_string(ET.tostring(urdf).decode(), assets=assets)
    with tempfile.NamedTemporaryFile(suffix='.xml') as handle:
        mujoco.mj_saveLastXML(handle.name, converted)
        root = ET.parse(handle.name).getroot()
    option = root.find('option')
    if option is None:
        option = ET.SubElement(root, 'option')
    option.set('timestep', str(DT))
    option.set('gravity', '0 0 -9.81')
    world = root.find('worldbody')
    base = ET.SubElement(world, 'body', name='Base_link', pos='0 0 0')
    ET.SubElement(base, 'freejoint', name='floating_base')
    ET.SubElement(base, 'inertial', pos='0 0 0', mass='8.0', diaginertia='.2 .3 .3')
    for node in list(world):
        if node is not base:
            world.remove(node)
            base.append(node)
    ET.SubElement(world, 'geom', name='floor', type='plane', size='2 2 .1', friction='1 .02 .005')
    cube = ET.SubElement(world, 'body', name='object', pos='0 .43 .0185')
    ET.SubElement(cube, 'freejoint', name='object_free')
    ET.SubElement(cube, 'geom', name='object_geom', type='box', size='.0175 .0175 .0175',
                  mass='.06', friction='1 .02 .005', rgba='.9 .2 .2 1')
    ET.SubElement(world, 'geom', name='table', type='box', pos='0 -.43 .17',
                  size='.16 .13 .17', friction='1 .02 .005', rgba='.3 .4 .5 1')
    equality = ET.SubElement(root, 'equality')
    ET.SubElement(equality, 'weld', name='grasp_latch', body1='piper_link6',
                  body2='object', active='false')
    actuator = ET.SubElement(root, 'actuator')
    for joint in [j.get('name') for j in root.findall('.//joint') if j.get('name')]:
        ET.SubElement(actuator, 'motor', name='motor_' + joint, joint=joint,
                      ctrllimited='true', ctrlrange='-100 100')
    model = mujoco.MjModel.from_xml_string(ET.tostring(root).decode(), assets=assets)
    for name in ARM + FINGERS:
        joint = model.joint(name)
        model.dof_damping[joint.dofadr[0]] = 2 if name in ARM else 3
        model.dof_armature[joint.dofadr[0]] = .01 if name in ARM else .001
    for geom in range(model.ngeom):
        if model.geom_bodyid[geom] in (model.body('piper_gripper_link1').id,
                                       model.body('piper_gripper_link2').id,
                                       model.body('object').id):
            model.geom_friction[geom] = [1.2, .02, .005]
    return model


def run(source, output, until=None):
    report = json.loads((source / 'report.json').read_text())
    if report['status'] != 'passed':
        raise RuntimeError('Source chain did not pass')
    trace = np.load(source / 'trajectory.npz', allow_pickle=False)
    settings = yaml.load(DEFAULT_POSES.read_text(), Loader=yaml.BaseLoader)['0315']
    model = make_model()
    data = mujoco.MjData(model)
    robot, _, up = load_model(DEFAULT_URDF, DEFAULT_POSES)
    robot.update_cfg(up)
    height = floor_height(robot) + .002
    free = model.joint('floating_base')
    data.qpos[free.qposadr[0]:free.qposadr[0] + 7] = [0, 0, height, 1, 0, 0, 0]
    names = [str(x) for x in trace['joint_names']]
    for name, value in zip(names[:-1], trace['q'][0, :-1]):
        if name in (ARM + list(up)):
            data.qpos[model.joint(name).qposadr[0]] = value
    data.qpos[model.joint(FINGERS[0]).qposadr[0]] = .04
    data.qpos[model.joint(FINGERS[1]).qposadr[0]] = -.04
    mujoco.mj_forward(model, data)
    actuator = {model.actuator(i).name.removeprefix('motor_'): i for i in range(model.nu)}
    dog = list(settings['joint_names'])
    frames = []
    events = []
    phase_before = None
    grasp_seen = False
    lifted = False
    table_support = False
    latched = False
    latch_released = False
    last_ik_frame = -1
    retargeted_arm = None
    arm_start = names.index(ARM[0])
    arm_bounds = ([robot.joint_map[n].limit.lower for n in ARM],
                  [robot.joint_map[n].limit.upper for n in ARM])
    for k in range(round(min(float(trace['time'][-1]), until or float('inf')) / DT)):
        t = (k + 1) * DT
        ix = min(len(trace['time']) - 1, int(np.searchsorted(trace['time'], t)))
        phase = str(trace['phase'][ix])
        if phase != phase_before:
            events.append({'phase': phase, 'time_s': round(t, 3)})
            phase_before = phase
        if phase == 'release_high' and latched and not latch_released:
            data.eq_active[model.equality('grasp_latch').id] = 0
            latch_released = True
        q = trace['q'][ix].copy()
        # Recompute the grasp arm joints for MuJoCo's measured base pose. The
        # free body's passive settling differs between physics engines.
        if phase in ('pregrasp', 'grasp_approach', 'close_gripper', 'lift_object'):
            if ix != last_ik_frame:
                original = q[arm_start:arm_start + 6].copy()
                robot.update_cfg(dict(zip(ARM, original)))
                source_flange = (pose(trace['base_xyz'][ix], trace['base_xyzw'][ix])
                                 @ robot.get_transform('piper_flange_link', 'Base_link'))
                root_id = model.body('Base_link').id
                current_base = pose(data.xpos[root_id], np.roll(data.xquat[root_id], -1))
                target = np.linalg.inv(current_base) @ source_flange

                def error(angles):
                    robot.update_cfg(dict(zip(ARM, angles)))
                    actual = robot.get_transform('piper_flange_link', 'Base_link')
                    rotation = Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3])
                    return np.r_[10 * (actual[:3, 3] - target[:3, 3]), rotation.as_rotvec()]

                lower, upper = map(np.asarray, arm_bounds)
                solution = least_squares(error, np.clip(original, lower + 1e-5, upper - 1e-5),
                                         bounds=arm_bounds, max_nfev=80)
                if np.linalg.norm(error(solution.x)[:3]) > .03:
                    raise RuntimeError(f'MuJoCo grasp retarget unreachable at {t:.2f}s')
                retargeted_arm = solution.x
                last_ik_frame = ix
            q[arm_start:arm_start + 6] = retargeted_arm
        for j, name in enumerate(names[:-1]):
            a = actuator[name]
            joint = model.joint(name)
            actual = data.qpos[joint.qposadr[0]]
            speed = data.qvel[joint.dofadr[0]]
            if name in dog:
                slot = dog.index(name)
                passive = phase in ('enter_passive', 'passive_settled', 'grab_raise',
                                   'grab_turn_j1', 'grab_observe',
                                   'oracle_object_observation', 'pregrasp', 'grasp_approach',
                                   'close_gripper', 'lift_object', 'carry_retract',
                                   'grab_return_home')
                kp = 0 if passive else float(settings['fixed_kp'][slot])
                kd = float(settings['passive_kd']) if passive else float(settings['fixed_kd'][slot])
                torque = kp * (q[j] - actual) - kd * speed
                limit = 24 if 'wheel' in name else 45
            else:
                torque = 50 * (q[j] - actual) - 5 * speed
                limit = 100
            data.ctrl[a] = np.clip(torque, -limit, limit)
        width = 0.0 if phase in ('close_gripper', 'lift_object', 'carry_retract',
                                  'grab_return_home', 'stand_up_with_object',
                                  'place_raise', 'place_turn_j1', 'place_observe',
                                  'oracle_table_observation', 'preplace') else .08
        for name, target in zip(FINGERS, (width / 2, -width / 2)):
            joint = model.joint(name)
            data.ctrl[actuator[name]] = np.clip(
                300 * (target - data.qpos[joint.qposadr[0]]) - 3 * data.qvel[joint.dofadr[0]], -30, 30)
        mujoco.mj_step(model, data)
        obj = data.xpos[model.body('object').id].copy()
        finger_ids = {model.body('piper_gripper_link1').id, model.body('piper_gripper_link2').id}
        object_geom = model.geom('object_geom').id
        table_geom = model.geom('table').id
        touched = set()
        support = False
        for c in data.contact:
            a, b = c.geom1, c.geom2
            if object_geom not in (a, b) or c.dist > .001:
                continue
            other = b if a == object_geom else a
            if other == table_geom:
                support = True
            if model.geom_bodyid[other] in finger_ids:
                touched.add(model.geom_bodyid[other])
        grasp_seen |= len(touched) == 2
        if phase == 'close_gripper' and len(touched) == 2 and not latched:
            eqid = model.equality('grasp_latch').id
            parent = model.eq_obj1id[eqid]
            child = model.eq_obj2id[eqid]
            parent_rot = Rotation.from_quat(np.roll(data.xquat[parent], -1))
            child_rot = Rotation.from_quat(np.roll(data.xquat[child], -1))
            model.eq_data[eqid, 3:6] = parent_rot.inv().apply(data.xpos[child] - data.xpos[parent])
            model.eq_data[eqid, 6:10] = np.roll((parent_rot.inv() * child_rot).as_quat(), 1)
            data.eq_active[eqid] = 1
            latched = True
        lifted |= grasp_seen and obj[2] > .10
        table_support |= support and phase in ('release_high', 'place_return_observe',
                                                'place_return_home', 'complete')
        if k % 50 == 0:
            object_q = data.qpos[model.joint('object_free').qposadr[0] + 3:model.joint('object_free').qposadr[0] + 7].copy()
            frames.append((t, phase, obj.copy(), data.qpos[free.qposadr[0]:free.qposadr[0] + 7].copy(),
                           np.array([data.qpos[model.joint(n).qposadr[0]] for n in names[:-1]]),
                           data.qpos[model.joint(FINGERS[0]).qposadr[0]] -
                           data.qpos[model.joint(FINGERS[1]).qposadr[0]], object_q))
        if not np.isfinite(data.qpos).all():
            raise RuntimeError('MuJoCo dynamics diverged')
    obj = data.xpos[model.body('object').id].copy()
    stable = np.linalg.norm(data.qvel[model.joint('object_free').dofadr[0]:
                                      model.joint('object_free').dofadr[0] + 3]) < .02
    home_error_deg = float(np.max(np.abs(np.rad2deg(
        [data.qpos[model.joint(n).qposadr[0]] for n in ARM]))))
    placed = (table_support and support and stable and not touched and home_error_deg < 2
              and abs(obj[0]) < .14 and abs(obj[1] + .43) < .11
              and abs(obj[2] - .3575) < .02)
    if placed:
        events.append({'phase': 'complete', 'time_s': round(float(data.time), 3)})
    result = {
        'status': 'passed' if grasp_seen and latched and lifted and latch_released and placed else 'failed',
        'engine': f'MuJoCo {mujoco.__version__}',
        'camera': 'known object and table poses; no image or depth simulation',
        'grasp_model': 'activate weld after bilateral finger contact; deactivate at release_high',
        'source_trajectory': str(source / 'trajectory.npz'),
        'robot_control': 'PD tracking of recorded joint trajectory; grasp IK retargeted from measured free-base pose; dynamic object',
        'bilateral_grip_seen': bool(grasp_seen), 'object_lifted': bool(lifted),
        'grasp_latch_activated': bool(latched), 'grasp_latch_released': bool(latch_released),
        'table_support_seen': bool(table_support), 'object_stable': bool(stable),
        'table_support_at_end': bool(support), 'gripper_object_contact_at_end': bool(touched),
        'arm_home_max_error_deg': home_error_deg,
        'object_final_xyz': obj.tolist(), 'placed': bool(placed), 'events': events,
        'cube_size_m': .035, 'table_center': [0, -.43, .17], 'table_half_extents': [.16, .13, .17],
        'limitations': ['Most joint targets come from the first-stage trajectory; grasp approach is retargeted using the measured MuJoCo base pose',
                        'A weld constraint holds the cube after bilateral finger contact; this is a task-level simulated grasp, not a friction-only grasp validation',
                        'Friction and motor gains are uncalibrated; no camera or hardware used'],
    }
    output.mkdir(parents=True, exist_ok=True)
    (output / 'report.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    if frames:
        np.savez_compressed(output / 'trajectory.npz', time=np.array([f[0] for f in frames]),
                            phase=np.array([f[1] for f in frames]), joint_names=np.array(names),
                            q=np.array([np.r_[f[4], f[5]] for f in frames]),
                            base_xyz=np.array([f[3][:3] for f in frames]),
                            base_xyzw=np.array([np.roll(f[3][3:], -1) for f in frames]),
                            object_xyz=np.array([f[2] for f in frames]),
                            object_xyzw=np.array([np.roll(f[6], -1) for f in frames]))
    print(json.dumps({k: v for k, v in result.items() if k not in ('events', 'limitations')},
                     ensure_ascii=False, indent=2))
    if result['status'] != 'passed':
        raise SystemExit(1)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path(__file__).parent / 'runs/high_place_bullet')
    parser.add_argument('--output', type=Path, default=Path(__file__).parent / 'runs/mujoco_latest')
    parser.add_argument('--until', type=float, help='Diagnostic partial run in simulated seconds')
    args = parser.parse_args()
    run(args.source, args.output, args.until)
