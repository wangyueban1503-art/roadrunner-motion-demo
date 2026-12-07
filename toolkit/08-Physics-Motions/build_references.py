"""Contact-aware retargeting of measured skating features to the reconstructed CAD.

Factory joint design is unavailable. This preserves the existing mechanical
limits while allowing the floating body's orientation to change freely.
"""
from pathlib import Path
import json,sys,xml.etree.ElementTree as ET
import numpy as np
import mujoco
from scipy.optimize import least_squares
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

LAB=Path(__file__).resolve().parent.parent
BASE=LAB/'08-Physics-Motions';OUT=BASE/'outputs';OUT.mkdir(exist_ok=True)
tree=ET.parse(LAB/'07-Retarget-Pipeline/model/Roadrunner-Shared.xml');xml=tree.getroot()
xml.set('model','Roadrunner experimental unassisted torque dynamics')
xml.find('compiler').set('meshdir',str(LAB/'03-MuJoCo/meshes'))
xml.find('option').set('timestep','.002')
for geom in xml.findall('.//geom'):
    if geom.get('name','').endswith('_tire_contact'):
        geom.set('solref','.006 1');geom.set('solimp','.95 .99 .001');geom.set('margin','.0005')
for j in xml.findall('.//joint'):
    if j.get('name','').startswith('base_'):
        j.set('limited','false');j.set('damping','0');j.attrib.pop('range',None)
act=xml.find('actuator');act.clear()
for side in ['L','R']:
    for name in ['Hip_yaw_demo','Hip_roll','Hip_pitch','Knee_pitch','Wheel_spin']:
        limit=1 if name=='Wheel_spin' else 4
        ET.SubElement(act,'motor',name=side+'_'+name,joint=side+'_'+name,ctrlrange=f'{-limit} {limit}',forcerange=f'{-limit} {limit}')
# Explicit assembly exclusions: do not make bearing/shaft overlap an external support.
contact=xml.find('contact')
if contact is None:contact=ET.SubElement(xml,'contact')
parts=json.loads((LAB/'07-Retarget-Pipeline/model/robot-profile.json').read_text(encoding='utf8'))['parts']
for a,b in [[0,1],[0,5],[1,2],[2,3],[3,4],[5,6],[6,7],[7,8]]:
    ET.SubElement(contact,'exclude',body1=parts[str(a)]['body'],body2=parts[str(b)]['body'])
tree.write(BASE/'Roadrunner-Physics.xml',encoding='utf8',xml_declaration=True)
M=mujoco.MjModel.from_xml_path(str(BASE/'Roadrunner-Physics.xml'));D=mujoco.MjData(M)
W=[M.body(s+'_05_Wheel').id for s in ['L','R']];T=M.body('01_Drum_shell_and_hip_frame').id
G=[M.geom(s+'_tire_contact').id for s in ['L','R']]
F=M.geom('ground').id;H=[M.geom(f'hull_{p:02d}').id for p in range(9)]
profile=json.loads((LAB/'07-Retarget-Pipeline/model/robot-profile.json').read_text(encoding='utf8'))

def geometry(q):
    D.qpos[:]=q;mujoco.mj_kinematics(M,D);mujoco.mj_comPos(M,D)
    wheel=D.xpos[W].copy();com=D.subtree_com[T].copy()
    gaps=np.array([mujoco.mj_geomDistance(M,D,F,g,.3,None) for g in G])
    floor=np.array([mujoco.mj_geomDistance(M,D,F,g,.3,None) for g in H])
    clear=np.array([mujoco.mj_geomDistance(M,D,H[a],H[b],.025,None) for a,b in profile['collisionPairs']])
    return wheel,com,gaps,floor,clear

def lerp_frame(motion,time):
    frames=motion['frames'];t=np.array([f['time'] for f in frames]);j=min(len(t)-2,max(0,int(np.searchsorted(t,time)-1)))
    a,b=frames[j],frames[j+1];u=np.clip((time-t[j])/(t[j+1]-t[j]),0,1)
    legs=[]
    for k in [0,1]:legs.append({name:(1-u)*np.array(a['legs'][k][name])+u*np.array(b['legs'][k][name]) for name in ['hip','knee','foot']})
    return (1-u)*np.array(a['root'])+u*np.array(b['root']),legs

def build(kind):
    human=json.loads((BASE/'sources'/('skating-features.json' if kind=='single' else 'jump-features.json')).read_text())
    # Single-support is a measured part of the skating take, extended in time.
    duration={'crouch':4.0,'single':4.0,'jump':3.0}[kind]
    times=np.linspace(0,duration,int(duration*60)+1)
    source_times={'crouch':np.r_[np.linspace(0,.4,len(times)//2),np.linspace(.4,0,len(times)-len(times)//2)],
                  'single':np.interp(times,[0,1.1,2.9,4],[.3,.55,.8,1.0]),
                  'jump':np.clip((times-.5)/np.sqrt(.198/human['legLength']),0,human['duration'])}[kind]
    root0,legs0=lerp_frame(human,source_times[0]);scale=.198/human['legLength']
    neutral=np.zeros(16);neutral[8]=neutral[13]=-.25;neutral[9]=neutral[14]=.5
    w0,_,g,_,_=geometry(neutral);neutral[2]-=np.mean(g)
    w0,com0,_,_,_=geometry(neutral)
    qs=[];contacts=[];source_contacts=[];previous=neutral.copy()
    columns=[0,1,2,3,4,5,6,7,8,9,11,12,13,14]
    lo=np.array([-.3,-.4,-.09,-.3,-.4,-.55,-.3,-.209,-.838,-.907,-.3,-.209,-.838,-.907])
    hi=np.array([.3,.4,.25,.3,.4,.55,.3,.209,.838,.907,.3,.209,.838,.907])
    posture_weights=np.array([.05,.05,.1,1,1,.1,.5,.2,.2,.25,.5,.2,.2,.25])
    if kind=='jump':
        selected=[columns.index(c) for c in [1,2,4,8,9]]
        columns=[1,2,4,8,9];lo=lo[selected];hi=hi[selected];posture_weights=posture_weights[selected]
    def symmetric(q):
        if kind=='jump':
            q[[0,3,5,6,7,11,12]]=0;q[13]=q[8];q[14]=q[9]
        return q
    human_flex=[];human_features=[]
    for time,source_t in zip(times,source_times):
        root,legs=lerp_frame(human,source_t)
        flex=np.array([np.arccos(np.clip(np.dot((l['knee']-l['hip'])/np.linalg.norm(l['knee']-l['hip']),(l['foot']-l['knee'])/np.linalg.norm(l['foot']-l['knee'])),-1,1)) for l in legs])
        human_flex.append(flex.tolist())
        source_index=min(len(human['frames'])-1,max(0,int(round(source_t*human['fps']))))
        before=human['frames'][max(0,source_index-1)];after=human['frames'][min(len(human['frames'])-1,source_index+1)]
        dt=max(1/human['fps'],after['time']-before['time'])
        ankle_velocity=[(np.array(after['legs'][s]['foot'])-np.array(before['legs'][s]['foot']))/dt for s in [0,1]]
        human_features.append({'sourceTime':float(source_t),'root':root.tolist(),'hipKneeAnkle':[{k:v.tolist() for k,v in leg.items()} for leg in legs],
          'kneeFlexion':flex.tolist(),'rootVelocity':((np.array(after['root'])-np.array(before['root']))/dt).tolist(),
          'ankleVelocity':[v.tolist() for v in ankle_velocity],'supportIntent':human['frames'][source_index]['contact']})
        if kind=='jump':flex[:]=np.mean(flex)
        phase=next(f['contact'] for f in reversed(human['frames']) if f['time']<=source_t+1e-8)
        c=np.array(phase,dtype=bool) if kind!='crouch' else np.ones(2,dtype=bool)
        if kind=='single' and (time<1 or time>3):c=np.ones(2,dtype=bool)
        if not c.any() and kind!='jump':c[:]=True
        source_contacts.append(phase);contacts.append(c.tolist())
        target=neutral.copy();target[[9,14]]=np.clip(flex,.06,.90);target[[8,13]]=-target[[9,14]]*.5
        move=np.array([0,-(root[2]-root0[2])*scale*.2,0])
        if kind in ['crouch','jump']:move[:]=0
        wheel_targets=w0+move
        # Lift derives from measured foot height relative to the support foot.
        for side in [0,1]:
            if not c[side]:wheel_targets[side,2]+=min(.055,max(.015,(legs[side]['foot'][1]-min(l['foot'][1] for l in legs))*scale))
        if not c.any():
            lift=max(0,(root[1]-root0[1])*scale*.45)
            wheel_targets[:,2]=w0[:,2]+lift
        def residual(x):
            q=target.copy();q[columns]=x;q=symmetric(q)
            w,com,gap,floor,clear=geometry(q)
            ref=target[columns]
            posture=(x-ref)*posture_weights
            desired_com=np.mean(w[c],axis=0) if c.any() else com
            if kind=='single':
                shift=min(np.clip((time-.1)/1.0,0,1),np.clip((3.9-time)/1.0,0,1));shift=shift*shift*(3-2*shift)
                desired_com=(1-shift)*np.mean(w,axis=0)+shift*w[0]
            support_error=(com[:2]-desired_com[:2])*np.array([80,60]) if c.any() else np.zeros(2)
            task=(w-wheel_targets)*np.array([7,4,60])[None,:]
            return np.r_[posture,task.ravel(),support_error,(x-previous[columns])*.15,
                         np.where(c,gap-.0002,0)*1800,np.maximum(0,-floor+.0001)*3000,np.maximum(0,.001-clear)*1500]
        fit=least_squares(residual,np.clip(previous[columns],lo+1e-7,hi-1e-7),bounds=(lo,hi),max_nfev=35,ftol=1e-5)
        q=target.copy();q[columns]=fit.x;q=symmetric(q);qs.append(q);previous=q
    q=np.array(qs)
    # Smooth before auditing; never smooth a pose after its geometry checks.
    if kind!='single':q=gaussian_filter1d(q,1.2,axis=0,mode='nearest')
    wheels=np.array([geometry(v)[0] for v in q]);speed=np.gradient(wheels,times,axis=0)[:,:,1]
    for side,index in enumerate([10,15]):q[:,index]=np.cumsum(speed[:,side]*np.gradient(times)/.05)
    audit=[]
    for t,pose,c in zip(times,q,contacts):
        w,com,gap,floor,clear=geometry(pose)
        audit.append({'time':float(t),'contact':c,'gaps':gap.tolist(),'floor':float(floor.min()),'clearance':float(clear.min()),'com':com.tolist()})
    result={'schema':'robot-complex-reference/1','id':kind,'duration':duration,'fps':60,'time':times.tolist(),'q':q.tolist(),'contact':contacts,
      'humanSource':'HDM_dg_07-01_01_120' if kind=='single' else 'HDM_dg_07-01_06_120',
      'sourceTime':source_times.tolist(),'humanKneeFlexion':human_flex,'humanFeatures':human_features,'sourceContact':source_contacts,'audit':audit,
      'provenance':'Measured HDM05 skating task features; robot-specific contact/COM IK; experimental time and amplitude adaptation',
      'validation':'kinematic-reference-only; torque rollout separate','mechanicalLimits':'existing provisional limits preserved; floating-body orientation is not a mechanical joint limit'}
    (OUT/(kind+'-reference.json')).write_text(json.dumps(result),encoding='utf8')
    (OUT/(kind+'-source-task-seed.json')).write_text(json.dumps(result),encoding='utf8')
    print(kind,'floor',min(a['floor'] for a in audit),'clear',min(a['clearance'] for a in audit),'single',sum(sum(c)==1 for c in contacts),'flight',sum(sum(c)==0 for c in contacts),flush=True)
    return result

if __name__=='__main__':
    for kind in sys.argv[1:] or ['crouch','single','jump']:build(kind)
