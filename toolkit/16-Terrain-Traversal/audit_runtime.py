"""Native collision/rolling audit of free-control traversal, not a prerecorded route."""
from pathlib import Path
import json,gzip,sys,xml.etree.ElementTree as ET
import numpy as np,mujoco
BASE=Path(__file__).resolve().parent;LAB=BASE.parent;MODEL=LAB/'07-Retarget-Pipeline/model/Roadrunner-Shared.xml'
recordname=sys.argv[1] if len(sys.argv)>1 else 'runtime-records.json.gz';reportname=sys.argv[2] if len(sys.argv)>2 else 'native-audit.json'
P=json.loads((MODEL.parent/'robot-profile.json').read_text(encoding='utf8'));records=json.loads(gzip.decompress((BASE/recordname).read_bytes()));report={'schema':'interactive-terrain-native-audit/1','scope':'Actual 120Hz runtime output; 9 native CAD convex hulls, tire cylinders, 24 non-neighbour pairs, scene AABBs/plane; original assembly exclusions. Kinematic only.','cases':{}}
for case in records:
 root=ET.parse(MODEL).getroot();root.find('compiler').set('meshdir',str((MODEL.parent/'../../03-MuJoCo/meshes').resolve()));world=root.find('worldbody');names=['ground']
 for i,o in enumerate(case['obstacles']):
  lo=np.array(o['min']);hi=np.array(o['max']);half=(hi-lo)/2;center=(hi+lo)/2
  if min(half)<.0005 or max(abs(center[[0,2]]))>4.1:continue
  name='scene_'+str(i);ET.SubElement(world,'geom',name=name,type='box',pos=f'{center[0]} {-center[2]} {center[1]}',size=f'{half[0]} {half[2]} {half[1]}');names.append(name)
 m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));d=mujoco.MjData(m);terrain=[m.geom(n).id for n in names];h=[m.geom(f'hull_{i:02d}').id for i in range(9)];w=[m.geom(s+'_tire_contact').id for s in ['L','R']];wb=[m.body(s+'_05_Wheel').id for s in ['L','R']];pairs=[(h[a],h[b]) for a,b in P['collisionPairs']];minimum=1;selfmin=1;gapmax=0;limits=0;positions=[];axes=[];cs=[];bad=[];qs=[]
 for f in case['frames']:
  q=np.array(f['q']);qs.append(q);d.qpos[:]=q;mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d);floor=min([mujoco.mj_geomDistance(m,d,a,b,.1,None) for a in h+w for b in terrain]+[float(c.dist) for c in d.contact if (int(c.geom1) in terrain and int(c.geom2) in h+w) or (int(c.geom2) in terrain and int(c.geom1) in h+w)]);clear=min([mujoco.mj_geomDistance(m,d,a,b,.03,None) for a,b in pairs]+[float(c.dist) for c in d.contact if (int(c.geom1),int(c.geom2)) in pairs or (int(c.geom2),int(c.geom1)) in pairs]);minimum=min(minimum,float(floor));selfmin=min(selfmin,float(clear));gaps=[min(mujoco.mj_geomDistance(m,d,a,b,.3,None) for b in terrain) for a in w];gapmax=max(gapmax,max([abs(gaps[i]) for i in range(2) if f['contact'][i]] or [0]));limits=max(limits,max(max(m.jnt_range[j,0]-q[j],q[j]-m.jnt_range[j,1],0) for j in [6,7,8,9,11,12,13,14]));positions.append(d.xpos[wb].copy());axes.append(d.xmat[wb].reshape(2,3,3)[:,:,0].copy());cs.append(f['contact'])
  if floor<-.0003 or clear<-.0002:bad.append({'time':f['t'],'floor':float(floor),'self':float(clear)})
 t=np.array([f['t'] for f in case['frames']]);vel=np.diff(positions,axis=0)/np.diff(t)[:,None,None];side=abs(np.sum(vel*np.array(axes)[1:],axis=2));contacts=np.array(cs)[1:];slip=float(side[contacts].max()) if contacts.any() else 0;v=np.gradient(qs,t,axis=0);row={'frames':len(qs),'sceneClearanceMinM':minimum,'selfClearanceMinM':selfmin,'supportGapMaxM':gapmax,'sideSlipMaxMps':slip,'jointLimitExcessRad':float(limits),'jointSpeedMaxRadps':float(abs(v[:,[7,8,9,12,13,14]]).max()),'badFrames':len(bad),'examples':bad[:5],'passed':not bad and limits<1e-7 and gapmax<.004 and slip<.04};report['cases'][case['name']]=row;print(case['name'],json.dumps(row),flush=True)
report['passed']=all(r['passed'] for r in report['cases'].values());(BASE/reportname).write_bytes(json.dumps(report,indent=2).encode('utf8'))
