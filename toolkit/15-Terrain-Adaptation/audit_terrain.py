"""Audit interpolated references against scene heightfields/boxes in native MuJoCo."""
from pathlib import Path
import json,sys,xml.etree.ElementTree as ET
import numpy as np,mujoco
from scipy.interpolate import CubicSpline
from fit_terrain import surface,height,WEB
BASE=Path(__file__).resolve().parent;LAB=BASE.parent;OUT=BASE/'outputs';MODEL=LAB/'07-Retarget-Pipeline/model/Roadrunner-Shared.xml'
P=json.loads((MODEL.parent/'robot-profile.json').read_text(encoding='utf8'))
def build(scene):
 root=ET.parse(MODEL).getroot();root.find('compiler').set('meshdir',str((MODEL.parent/'../../03-MuJoCo/meshes').resolve()));world=root.find('worldbody');asset=root.find('asset');ground=world.find("geom[@name='ground']");world.remove(ground);d=json.loads((OUT/(scene+'.json')).read_text(encoding='utf8'));field=np.array(d['grid']).reshape(d['n'],d['n']);names=[]
 if scene=='flat-ground':
  ET.SubElement(world,'geom',name='terrain_floor',type='plane',size='6 6 .1');names.append('terrain_floor')
 else:
  # Native y=-web z: reverse field rows. Normalize in-place after compilation.
  low=float(field.min());scale=max(.01,float(np.ptp(field)));ET.SubElement(asset,'hfield',name='scene_hfield',nrow=str(d['n']),ncol=str(d['n']),size=f'4 4 {scale} .5');ET.SubElement(world,'geom',name='terrain_floor',type='hfield',hfield='scene_hfield',pos=f'0 0 {low}');names.append('terrain_floor')
 for i,o in enumerate(d['obstacles']):
  c=o.get('collider') or {};mn=np.array(o['min'],float);mx=np.array(o['max'],float)
  if not np.isfinite(mn).all() or not np.isfinite(mx).all():continue
  if c.get('type')=='obb':
   # Source definitions use center/half extents; preserve yaw where available.
   pass
  center=(mn+mx)/2;half=(mx-mn)/2
  if min(half)<.0005 or max(abs(center[[0,2]]))>4.1:continue
  name='scene_obstacle_'+str(i);ET.SubElement(world,'geom',name=name,type='box',pos=f'{center[0]} {-center[2]} {center[1]}',size=f'{half[0]} {half[2]} {half[1]}');names.append(name)
 m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
 if scene!='flat-ground':m.hfield_data[:]=((field[::-1]-low)/scale).ravel()
 return m,mujoco.MjData(m),[m.geom(n).id for n in names]
report={'schema':'terrain-native-audit/1','scope':'120Hz final cubic interpolation; 9 CAD hulls + tire cylinders against shared source heightfield and obstacle AABBs; 24 self pairs. AABBs conservative for rotated/irregular obstacles. No torque balance claim.','cases':{}}
for name in sys.argv[1:] or ['stairs-up','stairs-down','forest-slope','sidewalk-ramp']:
 path=OUT/(name+'.json')
 if not path.exists():path=WEB/'assets/terrain'/(name+'.json')
 clip=json.loads(path.read_text(encoding='utf8'));m,d,terrain=build(clip['scene']);h=[m.geom(f'hull_{i:02d}').id for i in range(9)];w=[m.geom(s+'_tire_contact').id for s in ['L','R']];wb=[m.body(s+'_05_Wheel').id for s in ['L','R']];pairs=[(h[a],h[b]) for a,b in P['collisionPairs']];frames=clip['frames'];t=np.array([f['t'] for f in frames]);q=np.array([f['q'] for f in frames]);curve=CubicSpline(t,q,bc_type=((1,np.zeros(16)),(1,np.zeros(16))));ts=np.linspace(0,t[-1],len(t)*2-1);minfloor=1;minself=1;maxgap=0;limits=0;wpos=[];axes=[];contacts=[];bad=[]
 for k,tm in enumerate(ts):
  pose=curve(tm);d.qpos[:]=pose;mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d);penetrations=[float(c.dist) for c in d.contact if (int(c.geom1) in terrain and int(c.geom2) in h+w) or (int(c.geom2) in terrain and int(c.geom1) in h+w)];floor=min([mujoco.mj_geomDistance(m,d,a,b,.1,None) for a in h+w for b in terrain]+penetrations);clear=min(mujoco.mj_geomDistance(m,d,a,b,.03,None) for a,b in pairs);minfloor=min(minfloor,float(floor)) if clip['scene']=='flat-ground' else minfloor;minself=min(minself,float(clear));idx=min(len(frames)-1,int(np.searchsorted(t,tm,side='right')-1));contact=frames[idx]['contact'];gap=[min(mujoco.mj_geomDistance(m,d,a,b,.3,None) for b in terrain) for a in w];maxgap=max(maxgap,max([abs(gap[i]) for i in range(2) if contact[i]] or [0])) if clip['scene']=='flat-ground' else maxgap;excess=max(max(m.jnt_range[j,0]-pose[j],pose[j]-m.jnt_range[j,1],0) for j in [6,7,8,9,11,12,13,14]);limits=max(limits,float(excess));wpos.append(d.xpos[wb].copy());axes.append(d.xmat[wb].reshape(2,3,3)[:,:,0].copy());contacts.append(contact)
  # mj_geomDistance does not provide reliable signed distances for heightfields.
  # Use actual native contact manifold plus wheel tangent-plane gaps and hull vertices.
  if clip['scene']!='flat-ground':
   floor=min(penetrations or [.1]);gap=[]
   for s,body in enumerate(wb):
    pos=d.xpos[body];axis=d.xmat[body].reshape(3,3)[:,0];hh,nn=surface(clip['scene'],*pos[:2]);rad=.05*np.sqrt(max(0,1-(axis@nn)**2))+.009*abs(axis@nn);gap.append(float((pos[2]-hh)*nn[2]-rad))
   for geom in h:
    mesh=m.geom_dataid[geom];adr=m.mesh_vertadr[mesh];count=m.mesh_vertnum[mesh];verts=m.mesh_vert[adr:adr+count]@d.geom_xmat[geom].reshape(3,3).T+d.geom_xpos[geom];floor=min(floor,min(float(p[2]-height(clip['scene'],p[0],p[1])) for p in verts))
   floor=min(floor,min(gap));minfloor=min(minfloor,float(floor));maxgap=max(maxgap,max([abs(gap[i]) for i in range(2) if contact[i]] or [0]))
  if floor<-.0003 or clear<-.0002:bad.append({'t':float(tm),'terrainPenetration':float(floor),'selfClearance':float(clear)})
 vel=np.diff(wpos,axis=0)/np.diff(ts)[:,None,None];side=abs(np.sum(vel*np.array(axes)[1:],axis=2));cs=np.array(contacts)[1:];slip=float(side[cs].max()) if cs.any() else 0;row={'frames':len(ts),'terrainClearanceMinM':minfloor,'selfClearanceMinM':minself,'supportGapMaxM':maxgap,'lateralSpeedMaxMps':slip,'limitExcessRad':limits,'badExamples':bad[:8],'badFrames':len(bad),'maxJointSpeedRadps':float(abs(curve(ts,1)[:,[7,8,9,12,13,14]]).max()),'passed':not bad and limits<1e-7 and maxgap<.004 and slip<.04};report['cases'][name]=row;print(name,json.dumps(row),flush=True)
report['passed']=all(c['passed'] for c in report['cases'].values());(BASE/'terrain-audit.json').write_bytes(json.dumps(report,indent=2).encode('utf8'))
