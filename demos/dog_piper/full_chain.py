"""CPU rigid-body grab/place chain; oracle perception, no hardware or camera imports."""
from __future__ import annotations
import argparse
import importlib.util
import json
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
import numpy as np
import pybullet as p
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from demo import DEFAULT_URDF, DEFAULT_POSES, PROFILES, load_model, floor_height

ROOT = Path(__file__).resolve().parents[2]
DT = .001
ARM = PROFILES['joint_names']
TCP = np.array([0, 0, .1358])
HOME = np.zeros(6)


def transform(position, quaternion):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    t[:3, 3] = position
    return t


class Simulation:
    def __init__(self, output, fault=None):
        self.output = output
        self.fault = fault
        self.settings = yaml.load(DEFAULT_POSES.read_text(), Loader=yaml.BaseLoader)["0315"]
        output.mkdir(parents=True, exist_ok=True)
        self.model, self.down, self.up = load_model(DEFAULT_URDF, DEFAULT_POSES)
        self.arm = HOME.copy()
        self.dog_target = dict(self.up)
        self.mode = 'position'
        self.width = .08
        self.time = 0.
        self.phase = 'initialize'
        self.frames, self.events = [], []
        self.client = p.connect(p.DIRECT)
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(DT)
        p.setPhysicsEngineParameter(numSolverIterations=100, deterministicOverlappingPairs=1)
        self.ground = p.createMultiBody(0, p.createCollisionShape(p.GEOM_PLANE))
        root = ET.parse(DEFAULT_URDF).getroot()
        # Physics uses collision shapes and original inertias. Render original visuals separately.
        for node in list(root):
            if (node.tag == 'link' and node.get('name') in ('world', 'piper_gripper_link')) or (node.tag == 'joint' and node.get('name') in ('floating_base', 'piper_gripper')):
                root.remove(node)
        for link in root.findall('link'):
            for visual in link.findall('visual'):
                link.remove(visual)
        for mesh in root.findall('.//mesh'):
            mesh.set('filename', str((DEFAULT_URDF.parent / mesh.get('filename')).resolve()))
        self.model.update_cfg({**self.up, **dict(zip(ARM, self.arm)), 'piper_gripper': self.width})
        h = floor_height(self.model)
        with tempfile.NamedTemporaryFile(suffix='.urdf') as f:
            ET.ElementTree(root).write(f.name)
            self.robot = p.loadURDF(f.name, [0, 0, h + .002], flags=p.URDF_USE_INERTIA_FROM_FILE | p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT)
        self.joints = {p.getJointInfo(self.robot, i)[1].decode(): i for i in range(p.getNumJoints(self.robot))}
        self.links = {i: p.getJointInfo(self.robot, i)[12].decode() for i in self.joints.values()}
        self.links[-1] = 'Base_link'
        for name, q in {**self.up, **dict(zip(ARM, self.arm)), 'piper_gripper_joint1': self.width/2, 'piper_gripper_joint2': -self.width/2}.items():
            p.resetJointState(self.robot, self.joints[name], q)
        for index in [-1, *self.joints.values()]:
            p.changeDynamics(self.robot, index, lateralFriction=.8)
            if index >= 0:
                p.setJointMotorControl2(self.robot, index, p.VELOCITY_CONTROL, force=0)
        self.fingers = [self.joints['piper_gripper_joint1'], self.joints['piper_gripper_joint2']]
        for index in self.fingers:
            p.changeDynamics(self.robot, index, lateralFriction=1.2, spinningFriction=.01)
        self.cube_size = .035
        self.cube_initial = np.array([0., .43, self.cube_size/2 + .001])
        self.cube = p.createMultiBody(.06, p.createCollisionShape(p.GEOM_BOX, halfExtents=[self.cube_size/2]*3), basePosition=self.cube_initial)
        p.changeDynamics(self.cube, -1, lateralFriction=1.0)
        self.table_center = np.array([0, -.43, .34/2])
        self.table_half = np.array([.16, .13, .34/2])
        self.table = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=self.table_half), basePosition=self.table_center)
        self.names = list(self.down) + ARM + ['piper_gripper']

    def base_transform(self):
        # Bullet's base pose is its inertial frame, unlike the URDF link frame.
        pose = p.getBasePositionAndOrientation(self.robot)
        dynamics = p.getDynamicsInfo(self.robot, -1)
        return transform(*pose) @ np.linalg.inv(transform(dynamics[3], dynamics[4]))

    def actual_arm(self):
        return np.array([p.getJointState(self.robot, self.joints[n])[0] for n in ARM])

    def body_stable(self):
        linear, angular = p.getBaseVelocity(self.robot)
        return np.linalg.norm(linear) < .015 and np.linalg.norm(angular) < .06

    def event(self, name, **evidence):
        self.phase = name
        row = dict(phase=name, time_s=round(self.time, 3), **evidence)
        self.events.append(row)
        print(json.dumps(row, ensure_ascii=False), flush=True)

    def step(self):
        for name, target in self.dog_target.items():
            i = self.joints[name]
            q, velocity, *_ = p.getJointState(self.robot, i)
            wheel = 'wheel' in name
            slot = self.settings['joint_names'].index(name)
            kp = 0 if self.mode == 'passive' else float(self.settings['fixed_kp'][slot])
            kd = float(self.settings['passive_kd']) if self.mode == 'passive' else float(self.settings['fixed_kd'][slot])
            limit = 24 if wheel else 45
            torque = float(np.clip(kp * (target - q) - kd * velocity, -limit, limit))
            p.setJointMotorControl2(self.robot, i, p.TORQUE_CONTROL, force=torque)
        for name, target in zip(ARM, self.arm):
            p.setJointMotorControl2(self.robot, self.joints[name], p.POSITION_CONTROL,
                                   targetPosition=float(target), force=100, positionGain=.15, velocityGain=1)
        for index, sign in zip(self.fingers, (1, -1)):
            p.setJointMotorControl2(self.robot, index, p.POSITION_CONTROL,
                                   targetPosition=sign*self.width/2, force=10, positionGain=.1, velocityGain=1)
        p.stepSimulation()
        self.time += DT
        if round(self.time / DT) % 50 == 0:
            self.record()
        if round(self.time / DT) % 20 == 0:
            self.contact_fault(allow_fingers=True)
        if not np.isfinite(p.getBasePositionAndOrientation(self.robot)[0]).all():
            raise RuntimeError('Nonfinite dynamics')

    def record(self):
        q = [p.getJointState(self.robot, self.joints[n])[0] for n in self.names[:-1]]
        width = p.getJointState(self.robot, self.fingers[0])[0] - p.getJointState(self.robot, self.fingers[1])[0]
        base = self.base_transform()
        obj = p.getBasePositionAndOrientation(self.cube)
        self.frames.append((self.time, self.phase, q+[width], base[:3, 3], Rotation.from_matrix(base[:3, :3]).as_quat(), obj[0], obj[1]))

    def wait(self, seconds):
        for _ in range(round(seconds / DT)):
            self.step()

    def settle(self, timeout=6):
        stable = 0
        for _ in range(round(timeout/DT)):
            self.step()
            stable = stable + 1 if self.body_stable() else 0
            if stable >= 500:
                return
        raise RuntimeError(f'Body did not settle during {self.phase}')

    def move_dog(self, target, duration=4):
        start = {n:p.getJointState(self.robot, self.joints[n])[0] for n in target}
        self.mode = 'position'
        for k in range(round(duration/DT)):
            u = min(1, (k+1)*DT/duration); u = u*u*(3-2*u)
            self.dog_target = {n:(1-u)*start[n]+u*q for n,q in target.items()}
            self.step()
        self.settle()

    def contact_fault(self, allow_fingers=False):
        for c in p.getContactPoints(bodyA=self.robot):
            if c[8] >= -.002 or c[9] < .1:
                continue
            other, a, b = c[2], c[3], c[4]
            if other == self.ground and not self.links[a].startswith('piper'):
                continue
            if other == self.cube and allow_fingers and a in self.fingers:
                continue
            raise RuntimeError(f'Unexpected penetration: {self.links[a]} / {self.links.get(b, b) if other == self.robot else other}, {c[8]:.4f}m')

    def move_arm(self, target, duration=2, allow_fingers=False):
        start = self.actual_arm()
        for k in range(round(duration/DT)):
            u = (k+1)*DT/duration; u = u*u*(3-2*u)
            self.arm = (1-u)*start+u*target
            self.step()
            if k % 20 == 0:
                self.contact_fault(allow_fingers)
        self.wait(.3)
        error = float(np.max(np.abs(self.actual_arm()-target)))
        if error > .03:
            raise RuntimeError(f'Arm tracking error {error:.4f} rad')

    def ik(self, tcp_position, yaw, seed=None):
        target_R = Rotation.from_euler('xyz', [np.pi, 0, yaw]).as_matrix()
        world = np.eye(4); world[:3, :3] = target_R
        world[:3, 3] = np.asarray(tcp_position)-target_R@TCP
        target = np.linalg.inv(self.base_transform())@world
        def residual(q):
            self.model.update_cfg(dict(zip(ARM, q)))
            actual = self.model.get_transform('piper_flange_link', 'Base_link')
            return np.r_[actual[:3, 3]-target[:3, 3], Rotation.from_matrix(target[:3, :3].T@actual[:3, :3]).as_rotvec()]
        bounds = ([self.model.joint_map[n].limit.lower for n in ARM], [self.model.joint_map[n].limit.upper for n in ARM])
        q0 = self.actual_arm() if seed is None else seed
        result = least_squares(residual, np.clip(q0, np.array(bounds[0])+1e-5,np.array(bounds[1])-1e-5), bounds=bounds, max_nfev=200, gtol=1e-9, ftol=1e-9, xtol=1e-9)
        error = residual(result.x)
        if np.linalg.norm(error[:3]) > .002 or np.linalg.norm(error[3:]) > .02:
            raise RuntimeError(f'IK target unreachable: position={np.linalg.norm(error[:3]):.4f}m angle={np.linalg.norm(error[3:]):.4f}rad')
        return result.x

    def finger_contacts(self):
        contacts = p.getContactPoints(bodyA=self.robot, bodyB=self.cube)
        return {c[3] for c in contacts if c[9] > .1} >= set(self.fingers)

    def run(self):
        self.event('stand_initial')
        self.settle()
        self.event('lie_down_controlled')
        self.move_dog(self.down)
        self.event('enter_passive', kp=0, kd=float(self.settings['passive_kd']))
        self.mode = 'passive'; self.settle()
        self.event('passive_settled', base_height_m=float(self.base_transform()[2,3]))
        grab_observe = np.deg2rad(PROFILES['grab']['joint_degrees'])
        grab_raised = grab_observe.copy(); grab_raised[0] = 0
        self.event('grab_raise')
        self.move_arm(grab_raised)
        self.event('grab_turn_j1')
        self.move_arm(grab_observe)
        self.event('grab_observe')
        self.settle()
        self.event('oracle_object_observation', camera_simulated=False)
        position = np.array(p.getBasePositionAndOrientation(self.cube)[0])
        pre = position + [0,0,.12]
        self.event('pregrasp'); self.move_arm(self.ik(pre,-np.pi/2))
        self.settle()
        self.event('grasp_approach'); self.move_arm(self.ik(position,-np.pi/2), allow_fingers=True)
        self.event('close_gripper'); self.width = .08 if self.fault == 'no_grip' else 0; self.wait(1)
        if not self.finger_contacts():
            raise RuntimeError('No bilateral finger contact; grasp not confirmed')
        self.event('lift_object', bilateral_contact=True)
        self.move_arm(self.ik(position+[0,0,.15],-np.pi/2), allow_fingers=True)
        lifted = np.array(p.getBasePositionAndOrientation(self.cube)[0])
        if lifted[2] < position[2]+.08 or not self.finger_contacts():
            raise RuntimeError('Object did not remain gripped after lift')
        self.event('carry_retract', object_height_m=float(lifted[2]))
        self.move_arm(np.deg2rad(PROFILES['grab']['joint_degrees']), allow_fingers=True)
        self.event('grab_return_home')
        self.move_arm(HOME, 3, allow_fingers=True)
        self.event('stand_up_with_object'); self.move_dog(self.up,5)
        if not self.finger_contacts():
            raise RuntimeError('Object lost during stand up')
        place_observe = np.deg2rad(PROFILES['place']['joint_degrees'])
        place_raised = place_observe.copy(); place_raised[0] = 0
        self.event('place_raise'); self.move_arm(place_raised,3,allow_fingers=True)
        self.event('place_turn_j1'); self.move_arm(place_observe,3,allow_fingers=True)
        self.event('place_observe')
        self.settle()
        self.event('oracle_table_observation', camera_simulated=False)
        spec=importlib.util.spec_from_file_location('table_estimation',ROOT/'skills/place_skill/scripts/estimate_table.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        x,y=np.meshgrid(np.linspace(-.15,.15,101), np.linspace(-.55,-.31,81))
        points=np.column_stack([x.ravel(),y.ravel(),np.full(x.size,.34)])
        # The production estimator expects arm-base coordinates, not world coordinates.
        base=self.base_transform()@self.model.get_transform('piper_base_link','Base_link')
        cloud=(points-base[:3,3])@base[:3,:3]
        result=module.estimate_table(cloud,np.ones(len(cloud),bool),base[:3,:3].T@np.array([0,0,1]),footprint_radius=.026,object_height=self.cube_size)
        candidates=np.array(result['candidate_centers_base_m'])
        if not len(candidates):raise RuntimeError('No supported place candidate')
        world_candidates=candidates@base[:3,:3].T+base[:3,3]
        target=world_candidates[np.argmin(np.linalg.norm(world_candidates-np.array([0,-.43,.34]),axis=1))]
        (self.output/'table_analysis.json').write_text(json.dumps(result,indent=2))
        target=target+[0,0,self.cube_size/2]
        self.event('preplace', target_center_world_m=target.tolist())
        self.move_arm(self.ik(target+[0,0,.10],np.pi/2),allow_fingers=True)
        self.event('release_high', release_height_above_table_m=.10)
        self.width=.08;self.wait(.5)
        self.event('place_return_observe')
        self.move_arm(np.deg2rad(PROFILES['place']['joint_degrees']),3,allow_fingers=True)
        self.event('place_return_home')
        self.move_arm(HOME,3,allow_fingers=True)
        self.wait(1)
        pos=np.array(p.getBasePositionAndOrientation(self.cube)[0])
        velocity=p.getBaseVelocity(self.cube)
        support_force = sum(c[9] for c in p.getContactPoints(bodyA=self.cube,bodyB=self.table))
        gripper_contacts = p.getContactPoints(bodyA=self.robot,bodyB=self.cube)
        lower, upper = np.array(p.getAABB(self.cube))
        on_surface = np.all(lower[:2] > (self.table_center-self.table_half)[:2]) and np.all(upper[:2] < (self.table_center+self.table_half)[:2])
        if support_force < .1 or gripper_contacts or not on_surface or np.linalg.norm(velocity[0])>.01 or np.linalg.norm(velocity[1])>.1:
            raise RuntimeError('Released object is not stationary on table')
        self.event('complete', object_final_xyz=pos.tolist(), placed=True, support_force_N=float(support_force), object_speed_m_s=float(np.linalg.norm(velocity[0])), gripper_object_contacts=len(gripper_contacts))

    def save(self, failure=None):
        frames=self.frames
        if frames:
            np.savez_compressed(self.output/'trajectory.npz',time=np.array([f[0] for f in frames]),phase=np.array([f[1] for f in frames]),joint_names=np.array(self.names),q=np.array([f[2] for f in frames]),base_xyz=np.array([f[3] for f in frames]),base_xyzw=np.array([f[4] for f in frames]),object_xyz=np.array([f[5] for f in frames]),object_xyzw=np.array([f[6] for f in frames]))
        report={'status':'failed' if failure else 'passed','failure':failure,'events':self.events,'physics':'PyBullet 3.2.7, free base, gravity and contact; no object attachment constraints','timestep_s':DT,'fault_injection':self.fault,'collision_monitor':'Every 20 ms, abort on penetration >2 mm with contact force >0.1 N; expected dog-ground and finger-object contacts allowed. Not continuous path certification.','camera':'oracle scene poses and table surface points; no image/depth simulation','cube_size_m':self.cube_size,'table_center':self.table_center.tolist(),'table_half_extents':self.table_half.tolist(),'hardware_connected':False,'limitations':['URDF collision meshes use convex hulls in Bullet','Uncalibrated simulated friction and actuator gains','No camera, SAM segmentation, real hardware driver or deployment verification']}
        (self.output/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        p.disconnect(self.client)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=Path(__file__).parent/'runs/latest')
    parser.add_argument('--fault', choices=['no_grip'], help='Inject a failed closure to verify abort before lifting')
    args=parser.parse_args()
    sim=Simulation(args.output,args.fault)
    try:
        sim.run()
    except Exception as exc:
        sim.save(str(exc)); print(f'FAILED: {exc}',flush=True); raise SystemExit(1)
    sim.save();print('PASSED',flush=True)

if __name__=='__main__':main()
