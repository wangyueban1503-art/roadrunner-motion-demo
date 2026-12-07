"""Replay the shared trajectory in MuJoCo; optional unassisted PD rollout is explicitly separate."""
from pathlib import Path
import argparse,json,time
import numpy as np
import mujoco
from scipy.interpolate import BSpline

BASE=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser()
parser.add_argument('motion',nargs='?',default='hdm05-02')
parser.add_argument('--physics',action='store_true')
parser.add_argument('--headless',action='store_true')
args=parser.parse_args()
clip=json.loads((BASE/'outputs'/f'{args.motion}.json').read_text(encoding='utf8'))
model=mujoco.MjModel.from_xml_path(str(BASE/'model/Roadrunner-Shared.xml'))
data=mujoco.MjData(model)
ts=np.array([f['time'] for f in clip['frames']]);qs=np.array([f['qpos'] for f in clip['frames']])
curve=clip['curve'];spline=BSpline(curve['knots'],curve['controls'],curve['degree'])
wheel_velocities=np.gradient(qs,ts,axis=0)
data.qpos[:]=qs[0];mujoco.mj_forward(model,data)
viewer=None
if not args.headless:
    import mujoco.viewer
    viewer=mujoco.viewer.launch_passive(model,data)
    viewer.cam.distance=1.25;viewer.cam.elevation=-18
    viewer.opt.geomgroup[3]=0
errors=[];roll=[];minimum_z=[];max_contacts=0
steps=int(ts[-1]/model.opt.timestep)
for step in range(steps+1):
    if viewer and not viewer.is_running():break
    t=step*model.opt.timestep
    target=np.array([np.interp(t,ts,qs[:,i]) for i in range(model.nq)])
    target[curve['active']]=spline(t/curve['timeScale'])
    if args.physics:
        for actuator in range(model.nu):
            joint=model.actuator_trnid[actuator,0];name=model.joint(joint).name
            address=model.jnt_qposadr[joint]
            if name.endswith('Wheel_spin'):
                values=wheel_velocities[:,address]
                data.ctrl[actuator]=np.interp(t,ts,values)
            else:data.ctrl[actuator]=target[address]
        mujoco.mj_step(model,data)
        errors.append(float(np.sqrt(np.mean((data.qpos-target)**2))))
        roll.append(float(np.linalg.norm(data.qpos[4:6])))
        minimum_z.append(float(data.xpos[model.body('01_Drum_shell_and_hip_frame').id,2]))
        max_contacts=max(max_contacts,data.ncon)
        if not np.all(np.isfinite(data.qpos)):break
    else:
        data.qpos[:]=target;mujoco.mj_forward(model,data)
    if viewer:
        viewer.cam.lookat[:]=data.xpos[model.body('01_Drum_shell_and_hip_frame').id]+np.array([0,0,.2])
        viewer.sync();time.sleep(model.opt.timestep)
if viewer:viewer.close()
if args.physics:
    report={'mode':'unassisted-PD-open-loop-dynamic-rollout','motion':args.motion,
      'externalBaseActuators':False,'maxTrackingRmse':max(errors,default=0),
      'maxBaseTiltRadians':max(roll,default=0),'minBaseOriginHeightM':min(minimum_z,default=0),
      'maxContacts':max_contacts,'finite':bool(np.all(np.isfinite(data.qpos))),
      'balanceValidated':False,
      'note':'This is an open-loop tracking diagnostic using assumed masses/actuator gains; it is not a trained stabilizing controller.'}
    (BASE/'outputs'/f'{args.motion}-physics-rollout.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    print(json.dumps(report))
