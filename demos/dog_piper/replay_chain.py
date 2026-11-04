"""Render recorded physical simulation feedback, never interpolated command targets."""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import viser
from viser.extras import ViserUrdf
from demo import load_model, DEFAULT_URDF, DEFAULT_POSES

LABELS = {
 'initialize':'初始化', 'stand_initial':'站立稳定', 'lie_down_controlled':'受控趴下',
 'enter_passive':'切换阻尼', 'passive_settled':'阻尼趴卧稳定',
 'grab_raise':'抓取前先抬臂（J1 保持 0°）', 'grab_turn_j1':'抓取侧转 J1 至 −90°',
 'grab_observe':'左侧低头观察',
 'oracle_object_observation':'输入已知物体位姿', 'pregrasp':'到预抓取位', 'grasp_approach':'下降接近',
 'close_gripper':'闭爪与双指接触检查', 'lift_object':'抬起并检查物体保持', 'carry_retract':'携物回抓取观察位',
 'grab_return_home':'携物回零位',
 'stand_up_with_object':'携物受控起身',
 'place_raise':'放置前先抬臂（J1 保持 0°）', 'place_turn_j1':'放置侧转 J1 至 +90°',
 'place_observe':'右侧放置观察',
 'oracle_table_observation':'桌面分析', 'preplace':'到高位放置点',
 'release_high':'桌面上方松爪', 'place_return_observe':'回放置观察位',
 'place_return_home':'回零位', 'complete':'放置完成',
}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,default=Path(__file__).parent/'runs/latest')
    parser.add_argument('--port',type=int,default=8094)
    args=parser.parse_args()
    report=json.loads((args.run/'report.json').read_text())
    data=np.load(args.run/'trajectory.npz',allow_pickle=False)
    model,*_=load_model(DEFAULT_URDF,DEFAULT_POSES)
    server=viser.ViserServer(host='127.0.0.1',port=args.port,label='载臂狗 · 完整物理链路')
    server.gui.configure_theme(dark_mode=True,control_layout='floating')
    server.scene.set_up_direction('+z')
    root=server.scene.add_frame('/robot',show_axes=False)
    robot=ViserUrdf(server,model,root_node_name='/robot')
    server.scene.add_grid('/ground',width=3,height=3,plane='xy',cell_size=.1,section_size=.5)
    cube=server.scene.add_box('/object',dimensions=(report['cube_size_m'],)*3,color=(234,70,57))
    server.scene.add_box('/table',dimensions=tuple(2*np.array(report['table_half_extents'])),position=tuple(report['table_center']),color=(90,110,138))
    server.scene.add_label('/grab_label','抓取侧',position=(0,.7,.08))
    server.scene.add_label('/place_label','放置桌面',position=(0,-.65,.4))
    status='通过' if report['status']=='passed' else '中止'
    grasp_note = ('MuJoCo 在双指接触后启用仿真抓取约束，松爪时解除；不代表纯摩擦夹持验证。'
                  if 'grasp_latch_activated' in report else '物体未绑定机械臂。')
    server.gui.add_markdown(f'## 0 位 → 抬臂转向抓取 → 回零 → 起身 → 抬臂转向放置 → 回零\n**物理仿真结果：{status}** · {report.get("physics",report.get("engine",""))}\n\n重力 / 自由机身 / 接触与摩擦 / 夹爪\n\n相机输入由已知场景替代；{grasp_note}')
    phase=server.gui.add_markdown('')
    playing=server.gui.add_checkbox('播放',initial_value=False)
    replay=server.gui.add_button('从头播放完整链路')
    end=float(data['time'][-1])
    seek=server.gui.add_slider('仿真时间 / 秒',min=0,max=end,step=.05,initial_value=0)
    speed=server.gui.add_dropdown('速度',options=('0.5×','1×','2×'),initial_value='1×')
    stages=server.gui.add_dropdown('跳转阶段',options=tuple(dict.fromkeys(LABELS.get(e['phase'],e['phase']) for e in report['events'])),initial_value=LABELS[report['events'][0]['phase']])
    with server.gui.add_folder('验证与边界',expand_by_default=False):
        server.gui.add_markdown('回放的是物理引擎实际反馈，包括机身沉降与物体运动。\n\n成功要求：双指接触、抬起保持、携物起身、松爪后桌面支撑、回零后物体静止。\n\n仿真摩擦和执行器参数未经实机标定；碰撞网格使用凸包。未运行 SAM 或实机驱动。')
        if report.get('failure'):server.gui.add_markdown(f'**失败原因：** {report["failure"]}')
    @server.on_client_connect
    def connect(client):
        client.camera.position=(1.35,1.65,1.15)
        client.camera.look_at=(0,0,.25)
        client.camera.up_direction=(0,0,1)
    @replay.on_click
    def restart(_):
        seek.value=0;playing.value=True
    @stages.on_update
    def jump(_):
        playing.value=False
        seek.value=min(end,next(e['time_s'] for e in report['events'] if LABELS.get(e['phase'],e['phase'])==stages.value))
    last=time.monotonic(); previous=-1
    while True:
        now=time.monotonic();dt=min(now-last,.1);last=now
        if playing.value:
            seek.value=min(end,seek.value+dt*float(speed.value[:-1]))
            if seek.value>=end:playing.value=False
        i=min(len(data['time'])-1,int(np.searchsorted(data['time'],seek.value)))
        if i!=previous:
            with server.atomic():
                robot.update_cfg(dict(zip(data['joint_names'],data['q'][i])))
                root.position=data['base_xyz'][i]
                root.wxyz=np.roll(data['base_xyzw'][i],1)
                cube.position=data['object_xyz'][i]
                cube.wxyz=np.roll(data['object_xyzw'][i],1)
                label=LABELS.get(str(data['phase'][i]),str(data['phase'][i]))
                if i==len(data['time'])-1 and report['status']=='passed':label='放置完成 · 物体已离爪并稳定在桌面'
                phase.content=f'### {label}\n{data["time"][i]:.2f} / {end:.2f} s · 物体高度 {data["object_xyz"][i,2]:.3f} m'
            previous=i
        time.sleep(1/30)

if __name__=='__main__':main()
