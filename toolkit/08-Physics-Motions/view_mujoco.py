"""Inspect recorded engine states or the fitted reference in the native viewer."""
from pathlib import Path
import argparse,json,time
import numpy as np
import mujoco,mujoco.viewer
BASE=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('motion',choices=['crouch','single','jump'],default='crouch',nargs='?');p.add_argument('--reference',action='store_true');a=p.parse_args()
clip=json.loads((BASE/'outputs'/f"{a.motion}-{'reference' if a.reference else 'physics'}.json").read_text())
if a.reference:times=np.array(clip['time']);qs=np.array(clip['q'])
else:times=np.array([f['time'] for f in clip['frames']]);qs=np.array([f['qpos'] for f in clip['frames']])
m=mujoco.MjModel.from_xml_path(str(BASE/'Roadrunner-Physics.xml'));d=mujoco.MjData(m)
print('Fitted reference replay' if a.reference else 'Recorded torque-driven rollout replay; no live controller in this viewer')
with mujoco.viewer.launch_passive(m,d) as viewer:
    viewer.cam.distance=1.0;viewer.cam.elevation=-15;viewer.opt.geomgroup[3]=0
    start=time.perf_counter()
    while viewer.is_running():
        t=(time.perf_counter()-start)%(times[-1]+.6);t=min(t,times[-1])
        d.qpos[:]=[np.interp(t,times,qs[:,i]) for i in range(m.nq)];mujoco.mj_forward(m,d)
        viewer.cam.lookat[:]=[d.qpos[0],d.qpos[1],d.qpos[2]+.2];viewer.sync();time.sleep(1/60)
