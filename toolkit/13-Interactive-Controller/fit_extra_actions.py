"""CC0 human tasks -> wheel-leg tasks -> bounded whole-clip C2 fitting.

Human foot lifting in walk/jog becomes mild rolling weight transfer, not a claim
that this wheeled robot has learned human walking. No human bone angles copied.
"""
from pathlib import Path
import json,time,sys,hashlib
import numpy as np
import mujoco
from scipy.interpolate import BSpline
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.integrate import cumulative_trapezoid
BASE=Path(__file__).resolve().parent;LAB=BASE.parent;WEB=LAB/'05-GitHub-Deploy' if (LAB/'05-GitHub-Deploy').exists() else LAB.parent
MODEL=LAB/'07-Retarget-Pipeline/model/Roadrunner-Shared.xml'
if not MODEL.exists():MODEL=BASE/'model/Roadrunner-Shared.xml'
M=mujoco.MjModel.from_xml_path(str(MODEL));D=mujoco.MjData(M)
PROFILE=json.loads((MODEL.parent/'robot-profile.json').read_text());ACTIVE=np.array([2,4,5,7,8,9,12,13,14]);J=np.array([6,7,8,9,11,12,13,14])
GROUND=M.geom('ground').id;H=[M.geom(f'hull_{i:02d}').id for i in range(9)];PAIRS=[(H[a],H[b]) for a,b in PROFILE['collisionPairs']]
W=[M.geom(s+'_tire_contact').id for s in ['L','R']];WB=[M.body(s+'_05_Wheel').id for s in ['L','R']]
OUT=WEB/'assets/motions/interactive';OUT.mkdir(exist_ok=True)
def fk(q,jac=False):
    D.qpos[:]=q;mujoco.mj_kinematics(M,D);mujoco.mj_comPos(M,D)
    gaps=np.array([mujoco.mj_geomDistance(M,D,GROUND,g,.3,None) for g in W]);floor=np.array([mujoco.mj_geomDistance(M,D,GROUND,g,.3,None) for g in H]);clear=np.array([mujoco.mj_geomDistance(M,D,a,b,.03,None) for a,b in PAIRS])
    pos=D.xpos[WB].copy();axes=D.xmat[WB].reshape(2,3,3)[:,:,0].copy();js=np.zeros((2,3,16))
    if jac:
        for i,b in enumerate(WB):mujoco.mj_jacBody(M,D,js[i],None,b)
    return gaps,floor,clear,pos,axes,js
SPECS=[('cc0-idle','Idle_Loop','待机微调'),('cc0-low-move','Crouch_Fwd_Loop','低姿态滑行'),('cc0-low-hold','Crouch_Idle_Loop','低姿态保持'),
 ('cc0-prepare','Jump_Start','起跳准备'),('cc0-land','Jump_Land','落地缓冲'),('cc0-start','Jog_Fwd_Loop','启动重心转移'),('cc0-stop','Walk_Loop','减速恢复'),('cc0-weight-shift','Walk_Loop','缓速重心转移')]
def solve(spec):
    id,original,label=spec;paths=list((BASE/'inputs').glob('*.json'));source=None;source_path=None
    for p in paths:
        if p.name=='sources.json':continue
        d=json.loads(p.read_text(encoding='utf8'))
        if d.get('name')==original or d.get('sourceAnimation')==original or d.get('animationName')==original:source=d;source_path=p;break
    if source is None:raise FileNotFoundError(original+' source not extracted yet')
    started=time.time();frames=source['frames']
    if id=='cc0-prepare':
        # Jump_Start contains takeoff and flight too. Only the initial supported
        # preparation is appropriate for this separate grounded ability phase.
        heights=np.array([[f['legs'][s]['foot'][1] for s in [0,1]] for f in frames]);air=np.flatnonzero(np.min(heights-heights[0],axis=1)>.035)
        if len(air):frames=frames[:max(4,int(air[0]))]
    st=np.array([f['time'] for f in frames]);duration=max(1.6,min(3.,float(st[-1])*1.6));t=np.linspace(0,duration,max(80,int(duration*60)+1));source_t=t/duration*st[-1]
    flex=[];swing=[];foot=[]
    for side in [0,1]:
        raw=np.array([[f['legs'][side][k] for k in ['hip','knee','foot']] for f in frames]);u=raw[:,1]-raw[:,0];l=raw[:,2]-raw[:,1];cos=np.sum(u*l,axis=1)/np.maximum(1e-8,np.linalg.norm(u,axis=1)*np.linalg.norm(l,axis=1));fl=np.arccos(np.clip(cos,-1,1));sw=np.arctan2(-u[:,2],-u[:,1])
        flex.append(np.interp(source_t,st,fl));swing.append(np.interp(source_t,st,sw));foot.append(np.array([np.interp(source_t,st,raw[:,2,j]) for j in range(3)]).T)
    flex=np.array(flex).T;swing=np.array(swing).T;q=np.zeros((len(t),16));bend=.12+.72*np.tanh(flex/1.05)
    if id in ['cc0-start','cc0-stop','cc0-weight-shift']:bend=.30+(bend-bend.mean())*.5
    q[:,[9,14]]=-np.clip(bend,.10,.86);q[:,[8,13]]=-q[:,[9,14]]*.50+np.clip((swing-swing.mean(axis=0))*.12,-.08,.08)
    # A wheel keeps rolling support. Human step phase is retained as a source task,
    # while these locomotion adaptations use double rolling support throughout.
    speed=np.full(len(t),.12 if id=='cc0-low-move' else .08 if id=='cc0-weight-shift' else 0.)
    u=t/duration;s=u**3*(10-15*u+6*u*u)
    if id=='cc0-start':speed=.18*s
    if id=='cc0-stop':speed=.18*(1-s)
    q[:,1]=-cumulative_trapezoid(speed,t,initial=0)
    for pose in q:pose[2]-=fk(pose)[0].mean()-.0004
    preference=q.copy()
    # Fit one continuous bounded curve, rather than independent frame IK.
    knots=np.r_[np.zeros(4),np.linspace(0,duration,11)[1:-1],np.full(4,duration)];n=len(knots)-4;basis=BSpline(knots,np.eye(n),3);controls=np.linalg.lstsq(basis(t),q[:,ACTIVE],rcond=None)[0]
    low=np.array([-.10,-.18,-.18,-.16,-.80,-.90,-.16,-.80,-.90]);high=np.array([.15,.18,.18,.16,.80,.05,.16,.80,.05]);controls=np.clip(controls,low+1e-8,high-1e-8)
    sample=np.linspace(0,duration,48);history=[]
    for iteration in range(3):
        B=basis(sample);V=basis.derivative(1)(sample);A=basis.derivative(2)(sample);pref=np.array([np.interp(sample,t,q[:,j]) for j in ACTIVE]).T
        def residual(x):
            co=x.reshape(n,9);poses=B@co;vel=V@co;acc=A@co;blocks=[]
            for i,tm in enumerate(sample):
                pose=np.zeros(16);pose[1]=np.interp(tm,t,q[:,1]);pose[ACTIVE]=poses[i];g,f,c,p,axis,jac=fk(pose,True);dq=np.zeros(16);dq[1]=-np.interp(tm,t,speed);dq[ACTIVE]=vel[i];slip=np.sum((jac@dq)*axis,axis=1)
                blocks.append(np.r_[(poses[i]-pref[i])*[4,1,1,.8,1,1.6,.8,1,1.6],(g-.0004)*4000,np.maximum(0,.0001-f)*5000,np.maximum(0,.0006-c)*3000,slip*180,acc[i]*.015])
            return np.concatenate(blocks)
        nr=len(residual(controls.ravel()))//len(sample);sp=lil_matrix((nr*len(sample),n*9),dtype=int)
        for i in range(len(sample)):
            ids=np.flatnonzero(abs(B[i])+abs(V[i])+abs(A[i])>1e-12);sp[i*nr:(i+1)*nr,(ids[:,None]*9+np.arange(9)).ravel()]=1
        opt=least_squares(residual,controls.ravel(),bounds=(np.tile(low,n),np.tile(high,n)),jac_sparsity=sp.tocsr(),max_nfev=22,ftol=6e-4,xtol=6e-4,gtol=6e-4,x_scale='jac');controls=opt.x.reshape(n,9)
        dense=np.linspace(0,duration,int(duration*120)+1);maxgap=0;minfloor=1;minclear=1;maxslip=0;bad=[]
        for tm in dense:
            pose=np.zeros(16);pose[1]=np.interp(tm,t,q[:,1]);pose[ACTIVE]=basis(tm)@controls;g,f,c,p,axis,jac=fk(pose,True);dq=np.zeros(16);dq[1]=-np.interp(tm,t,speed);dq[ACTIVE]=basis.derivative(1)(tm)@controls;sl=np.abs(np.sum((jac@dq)*axis,axis=1)).max()
            maxgap=max(maxgap,float(abs(g).max()));minfloor=min(minfloor,float(f.min()));minclear=min(minclear,float(c.min()));maxslip=max(maxslip,float(sl))
            if abs(g).max()>.002 or f.min()<-.0002 or c.min()<-.0002 or sl>.035:bad.append(float(tm))
        report={'id':id,'supportGapMaxM':maxgap,'floorGapMinM':minfloor,'selfClearanceMinM':minclear,'lateralSpeedMaxMps':maxslip,'sampleRate':120,'passed':not bad,'seconds':time.time()-started};history.append(report);print(report,flush=True)
        if not bad:break
        sample=np.unique(np.r_[sample,bad[::max(1,len(bad)//16)]])
    q[:,ACTIVE]=basis(t)@controls;outframes=[];wheel=np.array([fk(pose)[3] for pose in q]);velocity=np.gradient(wheel,t,axis=0)
    for side,index in enumerate([10,15]):q[:,index]=cumulative_trapezoid(-velocity[:,side,1]/.05,t,initial=0)
    for i,tm in enumerate(t):
        pose=q[i];g,f,c,p,axis,jac=fk(pose);outframes.append({'time':float(tm),'sourceTime':float(source_t[i]),'qpos':pose.tolist(),'contact':[True,True],'feet':p[:,[0,2,1]].tolist()})
    data={'id':id,'name':label,'fps':60,'duration':duration,'frames':outframes,'curve':{'degree':3,'knots':knots.tolist(),'controls':controls.tolist(),'active':ACTIVE.tolist(),'timeScale':1},'jointOrder':PROFILE['jointOrder'],
      'source':{'name':'Quaternius Universal Animation Library','animation':original,'url':'https://quaternius.com/packs/universalanimationlibrary.html','license':'CC0-1.0','taskFile':source_path.name,'taskSha256':hashlib.sha256(source_path.read_bytes()).hexdigest()},
      'taskAdaptation':{'humanBoneAnglesCopied':False,'features':['sourceTime','hip-knee-ankle positions','knee flexion','thigh swing','source support intent'],'robotTasks':['bounded negative-knee branch preference','double rolling support','body height','lateral axle velocity','non-neighbour clearance'],
       'humanStepToWheel':'Walk/jog foot lifting adapted into rolling weight transfer; no humanoid walking/running claim.','sourceFormat':'glTF 2.0 skin/node animation, sampled at 120Hz','referenceTimeScale':duration/max(.001,float(st[-1]))},
      'validation':'kinematic-geometry-only','report':report,'fitHistory':history,'passedGeometryChecks':report['passed'],'rollingCheckPassed':report['passed']}
    (OUT/(id+'.json')).write_text(json.dumps(data,ensure_ascii=False,separators=(',',':')),encoding='utf8')
    tasks={'id':id,'source':data['source'],'sourceTimes':source_t.tolist(),'kneeFlexion':flex.tolist(),'thighSwing':swing.tolist(),'desiredForwardSpeed':speed.tolist(),'supportIntent':[[True,True]]*len(t),'jointPreference':preference.tolist(),'contactAdaptation':data['taskAdaptation']['humanStepToWheel']}
    (BASE/'outputs').mkdir(exist_ok=True);(BASE/'outputs'/(id+'-tasks.json')).write_text(json.dumps(tasks,separators=(',',':')),encoding='utf8')
    return data
if __name__=='__main__':
    selected=[s for s in SPECS if not sys.argv[1:] or s[0] in sys.argv[1:]]
    for s in selected:solve(s)
