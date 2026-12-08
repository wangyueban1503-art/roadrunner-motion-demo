"""Build the robot-space matching database and native FK contract. No physics rollout."""
from pathlib import Path
import json,hashlib,shutil
import numpy as np
import mujoco
from scipy.interpolate import BSpline
from scipy.spatial.transform import Rotation
BASE=Path(__file__).resolve().parent;LAB=BASE.parent
WEB=LAB/'05-GitHub-Deploy' if (LAB/'05-GitHub-Deploy').exists() else LAB.parent;OUT=WEB/'controller';OUT.mkdir(exist_ok=True)
MODEL=LAB/'07-Retarget-Pipeline/model/Roadrunner-Shared.xml'
if not MODEL.exists(): MODEL=BASE/'model/Roadrunner-Shared.xml'
M=mujoco.MjModel.from_xml_path(str(MODEL));D=mujoco.MjData(M)
PROFILE=json.loads((MODEL.parent/'robot-profile.json').read_text())
def rounded(x):return np.round(x,9).tolist()
def write(name,obj): (OUT/name).write_text(json.dumps(obj,ensure_ascii=False,separators=(',',':')),encoding='utf8')
bodies=[]
for b in range(M.nbody):
    js=range(M.body_jntadr[b],M.body_jntadr[b]+M.body_jntnum[b]) if M.body_jntnum[b] else []
    bodies.append({'name':M.body(b).name,'parent':int(M.body_parentid[b]),'pos':rounded(M.body_pos[b]),'quat':rounded(np.roll(M.body_quat[b],-1)),
      'joints':[{'index':int(M.jnt_qposadr[j]),'type':int(M.jnt_type[j]),'axis':rounded(M.jnt_axis[j]),'pos':rounded(M.jnt_pos[j])} for j in js]})
hulls=[]
for i in range(9):
    g=M.geom(f'hull_{i:02d}').id; mesh=M.geom_dataid[g]; verts=M.mesh_vert[M.mesh_vertadr[mesh]:M.mesh_vertadr[mesh]+M.mesh_vertnum[mesh]]
    rot=Rotation.from_quat(np.roll(M.geom_quat[g],-1));verts=rot.apply(verts)+M.geom_pos[g]
    hulls.append({'body':int(M.geom_bodyid[g]),'vertices':rounded(verts)})
wheels=[]
for s in ['L','R']:
    g=M.geom(s+'_tire_contact').id
    wheels.append({'body':int(M.geom_bodyid[g]),'center':rounded(M.geom_pos[g]),'axis':rounded(Rotation.from_quat(np.roll(M.geom_quat[g],-1)).apply([0,0,1])),
      'radius':float(M.geom_size[g,0]),'halfWidth':float(M.geom_size[g,1])})
tests=[]
for seed in range(6):
    q=np.zeros(16);q[[0,1,2,3,4,5]]=np.random.default_rng(seed).uniform(-.1,.1,6);q[6:]=np.random.default_rng(seed+20).uniform(-.5,.5,10)
    D.qpos[:]=q;mujoco.mj_kinematics(M,D)
    tests.append({'q':rounded(q),'positions':rounded(D.xpos),'rotations':rounded(np.roll(D.xquat,-1,axis=1))})
limits=[[-1e6,1e6] for _ in range(16)]
for j in range(M.njnt):
    if j>=6 and M.jnt_limited[j]:limits[j]=rounded(M.jnt_range[j])
geometry_tests=[];rng=np.random.default_rng(804);hids=[M.geom(f'hull_{i:02d}').id for i in range(9)]
for i in range(100):
    q=np.zeros(16)
    for j in [6,7,8,9,11,12,13,14]:q[j]=rng.uniform(*limits[j])
    D.qpos[:]=q;mujoco.mj_kinematics(M,D)
    clearance=min(mujoco.mj_geomDistance(M,D,hids[a],hids[b],.03,None) for a,b in PROFILE['collisionPairs'])
    if abs(clearance)>.0002:geometry_tests.append({'q':rounded(q),'collision':bool(clearance<0),'nativeClearance':float(clearance)})
write('robot.json',{'schema':'robot-runtime/1','modelHash':hashlib.sha256(MODEL.read_bytes()).hexdigest(),'bodies':bodies,'hulls':hulls,'wheels':wheels,'pairs':PROFILE['collisionPairs'],
 'limits':limits,'jointOrder':PROFILE['jointOrder'],'nativeFixtures':tests,'nativeGeometryFixtures':geometry_tests,'scope':'9 convex CAD envelopes / 24 non-neighbour pairs; original assembly and proximal hip bearing exclusions. Kinematics only; reconstructed model, provisional axes and limits.'})
catalog=json.loads((WEB/'assets/motions/catalog.json').read_text());clips=[]
for p in sorted((WEB/'assets/motions/interactive').glob('cc0-*.json')):
    d=json.loads(p.read_text())
    if not d['report']['passed']:continue
    catalog.append({'id':d['id'],'name':d['name'],'kinematicUrl':'./assets/motions/interactive/'+p.name,'license':'CC0-1.0','sourceUrl':d['source']['url']})
for entry in catalog:
    path=WEB/(entry['kinematicUrl'].removeprefix('./') if entry.get('kinematicUrl') else 'assets/motions/processed/'+entry['id']+'.json')
    data=json.loads(path.read_text());frames=data['frames'];old=np.array([f['time'] for f in frames]);ts=np.linspace(0,old[-1],int(old[-1]*60)+1)
    baked=np.array([f['qpos'] for f in frames]);q=np.array([np.interp(ts,old,baked[:,j]) for j in range(16)]).T
    v=np.gradient(q,ts,axis=0);a=np.gradient(v,ts,axis=0)
    if data.get('curve'):
        c=data['curve'];sp=BSpline(c['knots'],c['controls'],c['degree']);scale=c.get('timeScale',1)
        q[:,c['active']]=sp(ts/scale);v[:,c['active']]=sp.derivative(1)(ts/scale)/scale;a[:,c['active']]=sp.derivative(2)(ts/scale)/scale**2
    contact=np.array([frames[min(len(frames)-1,np.searchsorted(old,t))]['contact'] for t in ts],bool)
    source_t=np.interp(ts,old,[f.get('sourceTime',f['time']) for f in frames])
    raw_vel=v[:,:2].copy();raw_turn=v[:,3].copy();heading=q[:,3].copy()
    local_velocity=np.column_stack([np.cos(heading)*raw_vel[:,0]+np.sin(heading)*raw_vel[:,1],-np.sin(heading)*raw_vel[:,0]+np.cos(heading)*raw_vel[:,1]])
    # World movement belongs exclusively to the motor. Motion data supplies local posture.
    q[:,[0,1,3,10,15]]=0;v[:,[0,1,3,10,15]]=0;a[:,[0,1,3,10,15]]=0
    gaps=[]
    for pose in q:
        D.qpos[:]=pose;mujoco.mj_kinematics(M,D)
        row=[]
        for w in wheels:
            R=D.xmat[w['body']].reshape(3,3);ax=R@w['axis'];center=D.xpos[w['body']]+R@w['center']
            row.append(float(center[2]-w['radius']*np.sqrt(max(0,1-ax[2]**2))-w['halfWidth']*abs(ax[2])))
        gaps.append(row)
    phases=[];start=0
    for i in range(1,len(ts)+1):
        if i==len(ts) or not np.array_equal(contact[i],contact[start]):
            co=contact[start].tolist();phase='flight' if not any(co) else 'doubleSupport' if all(co) else 'leftSupport' if co[0] else 'rightSupport'
            phases.append({'start':float(ts[start]),'end':float(ts[min(i,len(ts)-1)]),'contact':co,'phase':phase});start=i
    if entry['id']=='complex-jump':
        air=np.flatnonzero(~contact.any(axis=1));take=float(ts[air[0]]);land=float(ts[min(len(ts)-1,air[-1]+1)])
        markers={'prepare':0,'takeoff':max(0,take-.12),'flight':take,'landing':land,'recover':min(float(ts[-1]),land+.18)}
    elif entry['id']=='complex-single':markers={'enter':0,'glide':float(ts[-1]*.25),'recover':float(ts[-1]*.8)}
    elif entry['id']=='complex-crouch':
        bottom=int(np.argmin(q[:,2]));markers={'enter':0,'hold':float(ts[bottom]),'recover':float(ts[min(len(ts)-1,bottom+int(.25*60))])}
    else:markers={'locomotion':0}
    clips.append({'id':entry['id'],'name':entry['name'],'duration':float(ts[-1]),'times':rounded(ts),'q':rounded(q),'v':rounded(v),'a':rounded(a),'contact':contact.tolist(),
      'gaps':rounded(gaps),'gapV':rounded(np.gradient(gaps,ts,axis=0)),'gapA':rounded(np.gradient(np.gradient(gaps,ts,axis=0),ts,axis=0)),
      'speed':rounded(np.linalg.norm(raw_vel,axis=1)),'localVelocity':rounded(local_velocity),'turn':rounded(raw_turn),'sourceTimes':rounded(source_t),'phases':phases,'markers':markers,
      'source':{'asset':str(path.relative_to(WEB)).replace('\\','/'),'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'url':entry.get('sourceUrl'),'license':entry.get('license','CC BY-SA 3.0')},
      'validation':'robot-specific offline fit + runtime geometric guard; not torque physics'})
idle_clip=next(c for c in clips if c['id']==('cc0-idle' if any(c['id']=='cc0-idle' for c in clips) else 'hdm05-02'));valid=[i for i,c in enumerate(idle_clip['contact']) if all(c)]
idle=min(valid,key=lambda i:np.linalg.norm(np.array(idle_clip['v'][i])[[4,5,7,8,9,12,13,14]]))
low=next(c for c in clips if c['id']==('cc0-low-hold' if any(c['id']=='cc0-low-hold' for c in clips) else 'complex-crouch'));li=int(np.argmin(np.array(low['q'])[:,2]))
write('library.json',{'schema':'robot-motion-database/1','version':'0.3.0','sampleRate':60,'clips':clips,'idle':{'clip':idle_clip['id'],'index':idle},'low':{'clip':low['id'],'index':li},
 'provenance':'HDM05 skating (CC BY-SA 3.0, Mueller et al. 2007) + Quaternius GLB animation (CC0). Source tasks -> robot-specific constrained continuous fit -> local-pose database. No direct human bone transfer.',
 'derivedAbilities':{'idle':'Low-velocity double-support pose from straight skating.','start-stop':'Source-pose and velocity task envelopes, not new captured actions.','crouchMove':'Low skating pose from crouch fit with rolling motor tasks.','lateral':'Steering task adapted within robot joint limits; not a newly captured clip.'}})
by_id={c['id']:c for c in clips}
def segment(clip,label,start=0,end=None):
    c=by_id[clip];return {'clip':clip,'phase':label,'start':start,'end':c['duration'] if end is None else end,'interruptible':False,'sourceLicense':c['source']['license']}
jump=by_id['complex-jump'];jm=jump['markers'];single=by_id['complex-single'];crouch=by_id['complex-crouch'];bottom=crouch['markers']['hold']
actions={
 'jump':[segment('cc0-prepare','prepare'),segment('complex-jump','takeoff',jm['takeoff'],jm['flight']),segment('complex-jump','flight',jm['flight'],jm['landing']),segment('cc0-land','landing'),segment('cc0-stop','recover',0,.55)],
 'single':[segment('complex-single','enter',0,.6),segment('complex-single','glide',.6,3.2),segment('complex-single','recover',3.2)],
 'crouch':[segment('complex-crouch','enter',0,max(.2,bottom)),segment('cc0-low-hold','hold',0,.65),segment('complex-crouch','recover',max(.2,bottom))],
 'start':[segment('cc0-start','start',0,.85)],'stop':[segment('cc0-stop','stop',0,.85)]}
write('action-graph.json',{'schema':'robot-action-graph/1','responsiveJump':{'phaseSeconds':{'prepare':.05,'takeoff':.04,'flight':.48,'landing':.14,'recover':.14},'wheelClearanceTargetM':.14,'source':'HDM05 complex-jump flight task + CC0 preparation/landing; retimed kinematic amplitude variant, not physical jump capability'},'actions':actions,'states':{'idle':['start','crouch','jump','single'],'start':['locomotion','stop'],'locomotion':['stop','crouch','jump','single'],
 'crouch':['lowMove','recover'],'jump':['prepare','takeoff','flight','landing','recover'],'single':['enter','glide','recover'],'recover':['idle','locomotion']},
 'rules':{'jump':'Queue full-body requests through takeoff/flight/landing; check common support at entry and return through contact transition.',
 'single':'Source support schedule, free rolling on support wheel; no dynamic balance claim.','steering':'Independent facing/travel, bounded hip steering, slow movement until wheels align.',
 'transitions':'Search compatible contact windows, C2 q/v/a correction, wheel-height IK, lateral-displacement projection, CAD GJK/ground/limit gate.'}})
(OUT/'DATA-LICENSE.txt').write_bytes((WEB/'assets/motions/hdm05/LICENSE-AND-ATTRIBUTION.txt').read_bytes().replace(b'\r\n',b'\n'))
print('Built',len(clips),'clips;',sum(len(c['times']) for c in clips),'robot frames;',sum(len(h['vertices']) for h in hulls),'CAD hull vertices',flush=True)
