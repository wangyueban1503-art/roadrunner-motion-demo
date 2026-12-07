"""Independent animation-first retargeting. Geometry only: no mj_step, forces or COM task."""
from pathlib import Path
import json,time,sys,hashlib
import numpy as np
import mujoco
from scipy.optimize import least_squares
from scipy.interpolate import BSpline
from scipy.sparse import lil_matrix
from scipy.ndimage import gaussian_filter1d
from scipy.integrate import cumulative_trapezoid
from scipy.spatial.transform import Rotation

BASE=Path(__file__).resolve().parent;LAB=BASE.parent;OUT=BASE/'outputs';OUT.mkdir(exist_ok=True)
MODEL=LAB/'07-Retarget-Pipeline/model/Roadrunner-Shared.xml'
M=mujoco.MjModel.from_xml_path(str(MODEL));D=mujoco.MjData(M)
PROFILE=json.loads((MODEL.parent/'robot-profile.json').read_text());ACTIVE=np.array([i for i in range(16) if i not in [10,15]])
GROUND=M.geom('ground').id;HULLS=[M.geom(f'hull_{i:02d}').id for i in range(9)]
WB=[M.body(s+'_05_Wheel').id for s in ['L','R']];WG=[M.geom(s+'_tire_contact').id for s in ['L','R']]
PAIRS=[(HULLS[a],HULLS[b]) for a,b in PROFILE['collisionPairs']]
def fk(q,jacobian=False):
    D.qpos[:]=q;mujoco.mj_kinematics(M,D);mujoco.mj_comPos(M,D)
    wheels=D.xpos[WB].copy();axes=D.xmat[WB].reshape(2,3,3)[:,:,0].copy()
    floor=np.array([mujoco.mj_geomDistance(M,D,GROUND,g,.3,None) for g in HULLS])
    gaps=np.array([mujoco.mj_geomDistance(M,D,GROUND,g,.3,None) for g in WG])
    clear=np.array([mujoco.mj_geomDistance(M,D,a,b,.025,None) for a,b in PAIRS])
    jac=np.zeros((2,3,16))
    if jacobian:
        for i,b in enumerate(WB):mujoco.mj_jacBody(M,D,jac[i],None,b)
    return wheels,axes,floor,gaps,clear,jac
def angle(v):return np.arctan2(v[0],v[2])
def wrap(v):return (v+np.pi)%(2*np.pi)-np.pi
def solve(kind):
    started=time.time();old_path=LAB/'08-Physics-Motions/outputs'/f'{kind}-reference.json'
    old=json.loads(old_path.read_text());times=np.array(old['time']);source_times=np.array(old['sourceTime']);contacts=np.array(old['contact'],dtype=bool)
    human=json.loads((BASE/'inputs'/('skating-120hz.json' if kind=='single' else 'jump-120hz.json')).read_text())
    ht=np.array([f['time'] for f in human['frames']]);scale=.198/human['legLength']
    def interp(values):return np.array([np.interp(source_times,ht,np.array(values)[:,j]) for j in range(len(values[0]))]).T
    roots=interp([f['root'] for f in human['frames']]);legs=[{k:interp([f['legs'][s][k] for f in human['frames']]) for k in ['hip','knee','foot']} for s in [0,1]]
    # Source headings are tasks; they are not copied onto an unrelated robot bone.
    headings=np.unwrap([angle(Rotation.from_quat(f['rotation']).apply([0,0,1])) for f in human['frames']]);heading=np.interp(source_times,ht,headings)
    origin_heading=heading[0];c,s=np.cos(origin_heading),np.sin(origin_heading)
    def aligned(v):
        v=np.array(v).copy();x=v[...,0].copy();z=v[...,2].copy();v[...,0]=c*x-s*z;v[...,2]=s*x+c*z;return v
    flex=[];swings=[];velocities=[]
    for side in [0,1]:
        leg=legs[side];upper=leg['knee']-leg['hip'];lower=leg['foot']-leg['knee'];dot=np.sum(upper*lower,axis=1)/np.linalg.norm(upper,axis=1)/np.linalg.norm(lower,axis=1)
        flex.append(np.arccos(np.clip(dot,-1,1)));u=aligned(upper);swings.append(np.arctan2(-u[:,2],-u[:,1]))
        raw=np.array([f['legs'][side]['foot'] for f in human['frames']]);v=np.gradient(raw,ht,axis=0);velocities.append(interp(gaussian_filter1d(v,2,axis=0).tolist()))
    flex=np.array(flex).T;swing=np.array(swings).T
    lo_f,hi_f=np.percentile(flex,[5,95]);normalized=np.clip((flex-lo_f)/max(.12,hi_f-lo_f),0,1)
    seed=np.zeros((len(times),16));seed[:,[9,14]]=-(.18+.67*normalized)
    seed[:,[8,13]]=-seed[:,[9,14]]*.5+np.clip((swing-swing[0])*.3,-.2,.2)
    root_delta=aligned(roots-roots[0]);seed[:,0]=root_delta[:,0]*scale*.5;seed[:,1]=-root_delta[:,2]*scale*.5
    seed[:,3]=np.clip(wrap(heading-origin_heading),-.45,.45)
    if kind in ['crouch','jump']:seed[:,[0,1,3]]=0
    # Small source-driven lean is retained; no static COM-over-wheel objective is used.
    hip_mid=(legs[0]['hip']+legs[1]['hip'])/2
    lateral=aligned(hip_mid-roots)[:,0];seed[:,5]=np.clip(-(lateral-lateral[0])/human['legLength']*.5,-.12,.12)
    for side,j in enumerate([6,11]):
        v=aligned(velocities[side]);theta=np.arctan2(v[:,0],v[:,2]);theta=(theta+np.pi/2)%np.pi-np.pi/2
        speed=np.linalg.norm(v[:,[0,2]],axis=1);theta=np.where(speed>.08,theta,seed[:,3])
        seed[:,j]=np.clip(np.unwrap(theta)-seed[:,3],-1.5,1.5) if kind=='single' else 0
    neutral=seed[0].copy();w0,_,_,g0,_,_=fk(neutral);neutral[2]-=np.mean(g0);w0=fk(neutral)[0]
    seed[:,2]=neutral[2]+(roots[:,1]-roots[0,1])*scale*.65
    targets=np.tile(w0,(len(times),1,1));tasks=[]
    for i in range(len(times)):
        for side in [0,1]:
            delta=aligned((legs[side]['foot'][i]-legs[side]['hip'][i])-(legs[side]['foot'][0]-legs[side]['hip'][0]))*scale*.8
            targets[i,side,0]+=seed[i,0]+delta[0];targets[i,side,1]+=seed[i,1]-delta[2]
            lift=max(0,legs[side]['foot'][i,1]-min(legs[0]['foot'][i,1],legs[1]['foot'][i,1]))*scale
            if not contacts[i].any():lift=max(0,legs[side]['foot'][i,1])*scale*.65
            targets[i,side,2]=w0[side,2]+(np.clip(lift,.005,.06) if not contacts[i,side] else 0)
        # Start within the support plane; later optimization operates on all channels together.
        if contacts[i].any():seed[i,2]-=np.mean(fk(seed[i])[3][contacts[i]])-.0003
        tasks.append({'time':float(times[i]),'sourceTime':float(source_times[i]),'humanRoot':roots[i].tolist(),
          'humanKneeFlexion':flex[i].tolist(),'ankleVelocity':[v[i].tolist() for v in velocities],
          'supportIntent':contacts[i].tolist(),'wheelPositionTask':targets[i].tolist(),'jointPreference':seed[i].tolist()})
    duration=times[-1];nctrl=min(23,max(13,int(duration*4)+3));inner=np.linspace(0,duration,nctrl-2)[1:-1]
    if kind=='jump':
        airborne=times[~contacts.any(axis=1)]
        if len(airborne):inner=np.unique(np.r_[inner,np.linspace(max(.001,airborne[0]-.04),min(duration-.001,airborne[-1]+.04),11)])
    knots=np.r_[np.zeros(4),inner,np.full(4,duration)];nctrl=len(knots)-4
    basis=BSpline(knots,np.eye(nctrl),3);controls=np.linalg.lstsq(basis(times),seed[:,ACTIVE],rcond=None)[0]
    low=np.r_[-.4,-.5,-.1,-.6,-.18,-.18,-2.094,-.209,-.838,-.907,-2.094,-.209,-.838,-.907];high=-low;high[2]=.25
    controls=np.clip(controls,low+1e-8,high-1e-8);sample=np.linspace(0,duration,max(44,nctrl*2));history=[]
    for round_id in range(2):
        B=basis(sample);V=basis.derivative(1)(sample);A=basis.derivative(2)(sample)
        target_q=np.array([np.interp(sample,times,seed[:,j]) for j in ACTIVE]).T
        target_w=np.array([[np.interp(sample,times,targets[:,side,k]) for k in range(3)] for side in [0,1]]).transpose(2,0,1)
        cs=contacts[np.minimum(len(times)-1,np.searchsorted(times,sample))]
        def residual(x):
            co=x.reshape(nctrl,14);poses=B@co;vel=V@co;acc=A@co;blocks=[]
            for i,values in enumerate(poses):
                q=np.zeros(16);q[ACTIVE]=values;w,axes,floor,gaps,clear,jac=fk(q,True);qd=np.zeros(16);qd[ACTIVE]=vel[i]
                slip=np.sum((jac@qd)*axes,axis=1)
                blocks.append(np.r_[(values-target_q[i])*np.r_[6,6,3,1,.7,.7,.5,.8,1,1.6,.5,.8,1,1.6],
                  ((w-target_w[i])*np.array([18,18,100 if not cs[i].any() else 18])).ravel(),acc[i]*.012,
                  np.where(cs[i],gaps-.0003,0)*3500,np.maximum(0,-floor+.0001)*5000,
                  np.maximum(0,.001-clear)*3000,np.where(cs[i],slip,0)*100])
            return np.concatenate(blocks)
        nrow=len(residual(controls.ravel()))//len(sample);sparsity=lil_matrix((len(sample)*nrow,nctrl*14),dtype=int)
        for i in range(len(sample)):
            support=np.flatnonzero(abs(B[i])+abs(V[i])+abs(A[i])>1e-12);cols=(support[:,None]*14+np.arange(14)).ravel();sparsity[i*nrow:(i+1)*nrow,cols]=1
        opt=least_squares(residual,controls.ravel(),bounds=(np.tile(low,nctrl),np.tile(high,nctrl)),jac_sparsity=sparsity.tocsr(),max_nfev=28,x_scale='jac',ftol=5e-4,xtol=5e-4,gtol=5e-4)
        controls=opt.x.reshape(nctrl,14);dense=np.linspace(0,duration,int(duration*120)+1);dq=np.zeros((len(dense),16));dq[:,ACTIVE]=basis(dense)@controls
        minfloor=1;minclear=1;maxgap=0;maxslip=0;bad=[]
        for tm,q in zip(dense,dq):
            intent=contacts[min(len(times)-1,np.searchsorted(times,tm))];w,ax,floor,gaps,clear,jac=fk(q,True)
            velocity=np.zeros(16);velocity[ACTIVE]=basis.derivative(1)(tm)@controls
            slip=np.abs(np.sum((jac@velocity)*ax,axis=1));gap=float(np.abs(gaps[intent]).max()) if intent.any() else 0
            minfloor=min(minfloor,float(floor.min()));minclear=min(minclear,float(clear.min()));maxgap=max(maxgap,gap)
            if intent.any():maxslip=max(maxslip,float(slip[intent].max()))
            if floor.min()<-.0002 or clear.min()<-.0002 or gap>.002:bad.append(tm)
        report={'round':round_id,'minFloorGapM':minfloor,'minSelfClearanceM':minclear,'maxSupportGapM':maxgap,'maxLateralSpeedMps':maxslip,'sampleRate':120};history.append(report);print(kind,report,flush=True)
        if not bad:break
        sample=np.unique(np.r_[sample,bad[::max(1,len(bad)//24)]])
    q=np.zeros_like(seed);q[:,ACTIVE]=basis(times)@controls;wheel=np.array([fk(p)[0] for p in q]);v=np.gradient(wheel,times,axis=0)
    for side,index in enumerate([10,15]):
        omega=[]
        for pose,velocity in zip(q,v[:,side]):
            axis=fk(pose)[1][side];tangent=np.cross(axis,[0,0,1]);tangent/=np.linalg.norm(tangent);omega.append(np.dot(velocity,tangent)/.05)
        q[:,index]=cumulative_trapezoid(omega,times,initial=0)
    frames=[]
    for tm,pose,intent,st in zip(times,q,contacts,source_times):
        w,ax,floor,gaps,clear,jac=fk(pose);quat=D.xquat[M.body('01_Drum_shell_and_hip_frame').id]
        frames.append({'time':float(tm),'sourceTime':float(st),'qpos':pose.tolist(),'position':[pose[0],pose[2],-pose[1]],'rotation':[quat[1],quat[3],-quat[2],quat[0]],
          'angles':[pose[[7,8,9]].tolist(),pose[[12,13,14]].tolist()],'steering':pose[[6,11]].tolist(),'wheels':pose[[10,15]].tolist(),'feet':[[p[0],p[2],-p[1]] for p in w],
          'contact':intent.tolist(),'sourceContact':intent.tolist(),'error':float(np.abs(gaps[intent]).max()) if intent.any() else 0})
    curve={'degree':3,'knots':knots.tolist(),'controls':controls.tolist(),'active':ACTIVE.tolist(),'timeScale':1}
    report=history[-1];report['geometryPassed']=minfloor>=-.0002 and minclear>=-.0002 and maxgap<.002
    report.update(variant='animation-first-kinematic',sourceFeatureFps=120,kneeBranch='negative preference, full original signed range preserved',staticCOMConstraint=False,dynamicsEnabled=False,
      previousReferenceSha256=hashlib.sha256(old_path.read_bytes()).hexdigest(),fitSeconds=time.time()-started)
    result={'schema':'robot-kinematic-comparison/1','id':'kinematic-'+kind,'duration':float(duration),'fps':60,'frames':frames,'curve':curve,'jointOrder':PROFILE['jointOrder'],
      'referenceReport':report,'kinematicComparison':True,'validation':'kinematic-geometry-only','source':old['humanSource'],'method':'120Hz source tasks -> robot-specific joint preferences and wheel tasks -> whole-clip C2 fit, contact and collision checks; no forces or static balance constraint'}
    (OUT/f'{kind}.json').write_text(json.dumps(result),encoding='utf8');(OUT/f'{kind}-tasks.json').write_text(json.dumps(tasks),encoding='utf8')
    qdot=np.gradient(q,times,axis=0);qddot=np.gradient(qdot,times,axis=0)
    qdot[:,ACTIVE]=basis.derivative(1)(times)@controls;qddot[:,ACTIVE]=basis.derivative(2)(times)@controls
    np.savez(OUT/f'{kind}-parameters.npz',time=times,q=q,qdot=qdot,qddot=qddot,contact=contacts)
if __name__=='__main__':
    for kind in sys.argv[1:] or ['crouch','single','jump']:solve(kind)
