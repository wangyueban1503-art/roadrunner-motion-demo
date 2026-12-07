"""Export separately labelled fitted references and actual torque rollouts."""
from pathlib import Path
import json,shutil
import numpy as np
import mujoco
from scipy.interpolate import make_interp_spline
BASE=Path(__file__).resolve().parent;LAB=BASE.parent;WEB=LAB/'04-Web-Demo/dist';DEST=WEB/'assets/motions/complex';DEST.mkdir(parents=True,exist_ok=True)
m=mujoco.MjModel.from_xml_path(str(BASE/'Roadrunner-Physics.xml'));d=mujoco.MjData(m)
torso=m.body('01_Drum_shell_and_hip_frame').id;wbody=[m.body(s+'_05_Wheel').id for s in ['L','R']]
profile=json.loads((LAB/'07-Retarget-Pipeline/model/robot-profile.json').read_text())
summary=[]
for kind in ['crouch','single','jump']:
    ref=json.loads((BASE/'outputs'/f'{kind}-reference.json').read_text())
    q=np.array(ref['q']);t=np.array(ref['time']);frames=[]
    for time,pose,contact,source_time,audit in zip(t,q,ref['contact'],ref['sourceTime'],ref['audit']):
        d.qpos[:]=pose;mujoco.mj_forward(m,d);quat=d.xquat[torso]
        frames.append({'time':time,'qpos':pose.tolist(),'sourceTime':source_time,
         'position':[pose[0],pose[2],-pose[1]],'rotation':[quat[1],quat[3],-quat[2],quat[0]],
         'angles':[pose[[7,8,9]].tolist(),pose[[12,13,14]].tolist()],'steering':pose[[6,11]].tolist(),'wheels':pose[[10,15]].tolist(),
         'feet':[[p[0],p[2],-p[1]] for p in d.xpos[wbody]],'contact':contact,'sourceContact':contact,
         'error':float(max(np.abs(np.array(audit['gaps'])[np.array(contact,dtype=bool)]),default=0))})
    minimum_floor=min(a['floor'] for a in ref['audit']);minimum_clear=min(a['clearance'] for a in ref['audit'])
    data={'id':'complex-'+kind,'schema':'robot-complex-preview/1','validation':'kinematic-reference-experimental',
      'duration':ref['duration'],'fps':ref['fps'],'jointOrder':profile['jointOrder'],'frames':frames,'source':ref['humanSource'],'curve':ref.get('curve'),'bezier':ref.get('bezier'),
      'referenceReport':{'minFloorGapM':minimum_floor,'minSelfClearanceM':minimum_clear,'geometryPassed':minimum_floor>=-.0002 and minimum_clear>=-.0002,
        'source':ref['humanSource'],'fitHistory':ref.get('fitHistory'),'method':ref.get('method'),'note':'Experimental retargeting; sampled checks are not a continuous-time collision proof.'}}
    (DEST/f'{kind}-reference.json').write_text(json.dumps(data),encoding='utf8')
    dynamic=json.loads((BASE/'outputs'/f'{kind}-physics.json').read_text())
    # Gains belong in the toolkit, not the lightweight browser playback payload.
    dynamic.pop('gainSchedule',None)
    for f in dynamic['frames']:f['sourceTime']=float(np.interp(f['time'],t,ref['sourceTime']))
    (DEST/f'{kind}-physics.json').write_text(json.dumps(dynamic),encoding='utf8')
    summary.append({'id':kind,'reference':data['referenceReport'],'physics':dynamic['physicsReport']})
shutil.copy2(BASE/'sources/HDM_dg_07-01_06_120.bvh',DEST/'HDM_dg_07-01_06_120.bvh')
shutil.copy2(BASE/'sources/HDM_dg_07-01_06_120.amc',DEST/'HDM_dg_07-01_06_120.amc')
shutil.copy2(BASE/'sources/source-manifest.json',DEST/'source-manifest.json')
(DEST/'physics-summary.json').write_text(json.dumps(summary,indent=2),encoding='utf8')
catalog_path=WEB/'assets/motions/catalog.json';catalog=json.loads(catalog_path.read_text())
catalog=[item for item in catalog if not item['id'].startswith('complex-')]
for kind,name in [('crouch','蹲起 · 小幅屈伸'),('single','单腿滑行 · 支撑转移'),('jump','跳跃 · 起跳与落地')]:
    catalog.append({'id':'complex-'+kind,'name':name,'description':'来自 HDM05 轮滑动作特征的机构适配；可比较拟合目标与力矩仿真',
      'url':'./assets/motions/hdm05/HDM_dg_07-01_01_120.bvh' if kind=='single' else './assets/motions/complex/HDM_dg_07-01_06_120.bvh',
      'format':'bvh','source':'HDM05 / Müller et al. (2007)','sourceUrl':'https://resources.mpi-inf.mpg.de/HDM05/others/index.html',
      'license':'CC BY-SA 3.0','licenseUrl':'https://creativecommons.org/licenses/by-sa/3.0/',
      'referenceUrl':'./assets/motions/complex/'+kind+'-reference.json','physicsUrl':'./assets/motions/complex/'+kind+'-physics.json'})
catalog_path.write_text(json.dumps(catalog,ensure_ascii=False,indent=2),encoding='utf8')
print('Exported 3 references, 3 actual physical rollouts, source files and catalogue')
