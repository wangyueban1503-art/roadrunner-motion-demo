"""CPU whole-clip retargeting with a shared MuJoCo model and native geometry distances.

This is constrained kinematic trajectory fitting, not a learned balance controller.
"""
from pathlib import Path
import json, time, sys
import numpy as np
import mujoco
from scipy.interpolate import BSpline
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.integrate import cumulative_trapezoid
from scipy.spatial.transform import Rotation

BASE=Path(__file__).resolve().parents[1]
PROFILE=json.loads((BASE/'model/robot-profile.json').read_text(encoding='utf8'))
M=mujoco.MjModel.from_xml_path(str(BASE/'model/Roadrunner-Shared.xml'))
D=mujoco.MjData(M)
ACTIVE=np.array([i for i in range(16) if i not in [10,15]])
NJ=len(ACTIVE)
GROUND=M.geom('ground').id
HULLS=[M.geom(f'hull_{i:02d}').id for i in range(9)]
PAIRS=[(HULLS[a],HULLS[b]) for a,b in PROFILE['collisionPairs']]
WHEELS=[M.geom(s+'_tire_contact').id for s in ['L','R']]
WBODY=[M.body(s+'_05_Wheel').id for s in ['L','R']]
TORSO=M.body('01_Drum_shell_and_hip_frame').id

def fk(q):
    D.qpos[:]=q
    mujoco.mj_kinematics(M,D)
    mujoco.mj_comPos(M,D)
    wheels=D.xpos[WBODY].copy()
    axles=D.xmat[WBODY].reshape(2,3,3)[:,:,0].copy()
    floor=np.array([mujoco.mj_geomDistance(M,D,GROUND,g,.2,None) for g in HULLS])
    gaps=np.array([mujoco.mj_geomDistance(M,D,GROUND,g,.2,None) for g in WHEELS])
    clearance=np.array([mujoco.mj_geomDistance(M,D,a,b,.025,None) for a,b in PAIRS])
    jac=np.zeros((2,3,M.nv))
    for i,body in enumerate(WBODY):mujoco.mj_jacBody(M,D,jac[i],None,body)
    return wheels,axles,floor,gaps,clearance,D.xquat[TORSO].copy(),jac

def scalar_metrics(t,q,contacts):
    records=[fk(v) for v in q]
    points=np.array([r[0] for r in records]);axes=np.array([r[1] for r in records])
    floor=np.array([r[2] for r in records]);gaps=np.array([r[3] for r in records]);clear=np.array([r[4] for r in records])
    velocity=np.gradient(points,t,axis=0)
    lateral=np.abs(np.sum(velocity*axes,axis=2))
    mask=np.asarray(contacts,dtype=bool)
    joint_columns=[6,7,8,9,11,12,13,14]
    qv=np.gradient(q[:,joint_columns],t,axis=0)
    qa=np.gradient(qv,t,axis=0);qj=np.gradient(qa,t,axis=0)
    return {'maxPenetrationM':float(max(0,-floor.min())),'minSelfClearanceM':float(clear.min()),
      'collisionFrames':int(np.any(clear < -.0002,axis=1).sum()),
      'groundPenetrationFrames':int(np.any(floor < -.0002,axis=1).sum()),
      'supportGapMaxM':float(np.max(np.abs(gaps[mask]))) if mask.any() else 0,
      'meanLateralSpeedMps':float(lateral[mask].mean()) if mask.any() else 0,
      'maxLateralSpeedMps':float(lateral[mask].max()) if mask.any() else 0,
      'sampledMaxJointAcceleration':float(np.abs(qa).max()),'sampledRmsJointJerk':float(np.sqrt(np.mean(qj*qj))),
      'testedFrames':len(q)},records

def process(identifier):
    source=json.loads((BASE/'inputs'/f'{identifier}.json').read_text(encoding='utf8'))
    rt=np.array([f['time'] for f in source['frames']]);ref=np.array([f['q'] for f in source['frames']])
    ref[:,3]=np.unwrap(ref[:,3])
    for i in [6,11]:ref[:,i]=np.unwrap(ref[:,i]);ref[:,i]=np.clip(ref[:,i],-np.deg2rad(120),np.deg2rad(120))
    old=source['previousFrames'];oldq=[]
    for f in old:
        # Convert the old web Y-up pose into the same Z-up MuJoCo coordinates.
        quat=np.array(f['rotation']);r=Rotation.from_quat([quat[0],-quat[2],quat[1],quat[3]])
        yaw=r.as_euler('ZYX')[0]
        a=[f['position'][0],-f['position'][2],f['position'][1],yaw,0,0]
        for side in [0,1]:a += [f['steering'][side],*f['angles'][side],f['wheels'][side]]
        oldq.append(a)
    oldq=np.array(oldq)
    before,_=scalar_metrics(rt,oldq,[f['contact'] for f in old])
    duration=float(rt[-1]);nctrl=max(9,min(25,int(np.ceil(duration*3))+3))
    knots=np.r_[np.zeros(4),np.linspace(0,duration,nctrl-2)[1:-1],np.full(4,duration)]
    basis=BSpline(knots,np.eye(nctrl),3)
    times=np.linspace(0,duration,max(24,nctrl*2))
    low=np.full(16,-np.inf);high=np.full(16,np.inf)
    for j in range(M.njnt):
        if M.jnt_limited[j]:low[j],high[j]=M.jnt_range[j]
    low[:2]=ref[:,:2].min(axis=0)-.2;high[:2]=ref[:,:2].max(axis=0)+.2
    low[2],high[2]=-.10,.12
    low[3],high[3]=ref[:,3].min()-.35,ref[:,3].max()+.35
    low[4:6],high[4:6]=-.18,.18
    low,high=low[ACTIVE],high[ACTIVE]
    b=basis(rt)
    initial=np.linalg.lstsq(b,ref[:,ACTIVE],rcond=None)[0]
    initial=np.clip(initial,low+1e-6,high-1e-6)
    qweight=np.array([9,9,3,1.1,3,3, .7,1.5,1.3,2.2, .7,1.5,1.3,2.2])
    started=time.time()
    history=[]
    solution=initial
    for round_id in range(3):
        B=basis(times);V=basis.derivative(1)(times);A=basis.derivative(2)(times)
        targets=np.array([np.interp(times,rt,ref[:,j]) for j in ACTIVE]).T
        contacts=np.array([[source['frames'][min(len(rt)-1,int(np.searchsorted(rt,t)))]['contact'][s] for s in [0,1]] for t in times])
        fullref=np.array([np.interp(times,rt,ref[:,j]) for j in range(16)]).T
        def residual(x):
            controls=x.reshape(nctrl,NJ)
            values=B@controls;vel=V@controls;acc=A@controls
            poses=fullref.copy();poses[:,ACTIVE]=values
            geometry=[fk(q) for q in poses]
            blocks=[]
            for i,(points,axes,floor,gaps,clear,_,jac) in enumerate(geometry):
                items=[(values[i]-targets[i])*qweight,
                  acc[i]*.035,
                  np.maximum(0,np.abs(vel[i])-np.r_[.5,.5,.35,1.6,1.6,1.6,np.full(8,2.1)])*1.5,
                  np.maximum(0,-floor+.0002)*5000,
                  np.maximum(0,.0015-clear)*3500,
                  np.where(contacts[i],gaps-.00025,0)*4000]
                full_velocity=np.zeros(16);full_velocity[ACTIVE]=vel[i]
                movement=jac@full_velocity
                axle_horizontal=axes.copy();axle_horizontal[:,2]=0
                axle_horizontal/=np.maximum(1e-9,np.linalg.norm(axle_horizontal,axis=1)[:,None])
                landing=contacts[i]|contacts[min(i+1,len(times)-1)]
                items.append(np.where(landing,np.sum(movement*axle_horizontal,axis=1),0)*150)
                # Rest-to-rest boundary velocities are part of the whole-clip fit.
                items.append(vel[i]*(.8 if i in [0,len(times)-1] else 0))
                blocks.append(np.concatenate(items))
            return np.concatenate(blocks)
        block_size=len(residual(solution.ravel()))//len(times)
        sparsity=lil_matrix((len(times)*block_size,nctrl*NJ),dtype=int)
        for i in range(len(times)):
            supports=np.where(np.any(np.abs(B[max(0,i-1):i+1])>1e-12,axis=0))[0]
            # Derivative basis has the same local support (endpoint zeros can differ).
            supports=np.union1d(supports,np.where((np.abs(V[i])+np.abs(A[i]))>1e-12)[0])
            cols=(supports[:,None]*NJ+np.arange(NJ)).ravel()
            sparsity[i*block_size:(i+1)*block_size,cols]=1
        fit=least_squares(residual,solution.ravel(),bounds=(np.tile(low,nctrl),np.tile(high,nctrl)),
          jac_sparsity=sparsity.tocsr(),method='trf',x_scale='jac',ftol=2e-4,xtol=2e-4,gtol=2e-4,max_nfev=70)
        solution=fit.x.reshape(nctrl,NJ)
        test_t=np.linspace(0,duration,int(np.ceil(duration*120))+1)
        test_q=np.array([np.interp(test_t,rt,ref[:,j]) for j in range(16)]).T
        test_q[:,ACTIVE]=basis(test_t)@solution
        test_contact=np.array([source['frames'][min(len(rt)-1,int(np.searchsorted(rt,t)))]['contact'] for t in test_t])
        checked,geo=scalar_metrics(test_t,test_q,test_contact)
        history.append({'round':round_id,'cost':float(fit.cost),'evaluations':fit.nfev,**checked})
        print(identifier,'round',round_id,checked,'seconds',round(time.time()-started,1),flush=True)
        bad=[]
        test_velocity=np.zeros_like(test_q);test_velocity[:,ACTIVE]=basis.derivative(1)(test_t)@solution
        for t,g,c,qd in zip(test_t,geo,test_contact,test_velocity):
            velocity=g[6]@qd
            axle=g[1].copy();axle[:,2]=0;axle/=np.maximum(1e-9,np.linalg.norm(axle,axis=1)[:,None])
            lateral=np.abs(np.sum(velocity*axle,axis=1))
            if g[2].min()<-.0002 or g[4].min()<-.0002 or np.max(np.abs(g[3][c]))>.002 or np.max(lateral[c])>.008:bad.append(t)
        if not bad:break
        # Refit at actual offending between-knot instants rather than trusting only control points.
        times=np.unique(np.r_[times,np.array(bad)[::max(1,len(bad)//24)]])
    # A shared continuous spline gives C2 joint trajectories; retime to bounded speeds/accelerations/jerk.
    dense=np.linspace(0,duration,int(np.ceil(duration*120))+1)
    dq=basis.derivative(1)(dense)@solution;ddq=basis.derivative(2)(dense)@solution;jq=basis.derivative(3)(dense)@solution
    active_joints=np.arange(6,NJ)
    factor=max(1,float(np.abs(dq[:,active_joints]).max()/2.1),float(np.sqrt(np.abs(ddq[:,active_joints]).max()/8)),float(np.cbrt(np.abs(jq[:,active_joints]).max()/80)))
    output_t=np.linspace(0,duration,int(np.ceil(duration*60))+1)
    output_q=np.array([np.interp(output_t,rt,ref[:,j]) for j in range(16)]).T
    output_q[:,ACTIVE]=basis(output_t)@solution
    contacts=np.array([source['frames'][min(len(rt)-1,int(np.searchsorted(rt,t)))]['contact'] for t in output_t])
    after,geometry=scalar_metrics(output_t,output_q,contacts)
    points=np.array([r[0] for r in geometry]);axes=np.array([r[1] for r in geometry])
    tangent=np.cross(axes,np.array([0,0,1]));tangent/=np.maximum(1e-9,np.linalg.norm(tangent,axis=2)[:,:,None])
    omega=np.sum(np.gradient(points,output_t,axis=0)*tangent,axis=2)/.05
    factor=max(factor,float(np.abs(omega).max()/10))
    for side,index in enumerate([10,15]):output_q[:,index]=cumulative_trapezoid(omega[:,side],output_t,initial=0)
    output_t*=factor
    after,geometry=scalar_metrics(output_t,output_q,contacts)
    after.update({'maxJointSpeed':float(np.abs(dq[:,active_joints]).max()/factor),
      'maxJointAcceleration':float(np.abs(ddq[:,active_joints]).max()/factor**2),
      'maxJointJerk':float(np.abs(jq[:,active_joints]).max()/factor**3),
      'extraTimeScale':factor,'fitSeconds':time.time()-started,
      'jointTrackingRmseRad':float(np.sqrt(np.mean(((basis(rt)@solution)[:,6:]-ref[:,ACTIVE][:,6:])**2)))})
    frames=[]
    for t,q,c,g in zip(output_t,output_q,contacts,geometry):
        wquat=g[5];rotation=[float(wquat[1]),float(wquat[3]),float(-wquat[2]),float(wquat[0])]
        frames.append({'time':float(t),'position':[float(q[0]),float(q[2]),float(-q[1])],'rotation':rotation,
          'angles':[[float(q[j]) for j in [7,8,9]],[float(q[j]) for j in [12,13,14]]],
          'steering':[float(q[6]),float(q[11])],'wheels':[float(q[10]),float(q[15])],
          'feet':[[float(p[0]),float(p[2]),float(-p[1])] for p in g[0]],
          'contact':list(map(bool,c)),'sourceContact':list(map(bool,c)),
          'qpos':list(map(float,q)),'error':float(max(0,np.max(np.abs(g[3][c]))))})
    passed=after['maxPenetrationM']<.0002 and after['minSelfClearanceM']>=-.0002 and after['supportGapMaxM']<.002
    result={'schema':'robot-motion-validated/2','id':identifier,'name':source['name'],'source':source['source'],
      'method':'whole-clip-C2-spline-fit-with-MuJoCo-CAD-collision-distances','validation':'kinematic-geometry-only',
      'passedGeometryChecks':passed,'duration':float(output_t[-1]),'fps':(len(output_t)-1)/output_t[-1],
      'timeScale':source['timeScale']*factor,'robot':source['robot'],'jointOrder':PROFILE['jointOrder'],
      'curve':{'degree':3,'knots':knots.tolist(),'controls':solution.tolist(),'active':ACTIVE.tolist(),'timeScale':factor},
      'limits':PROFILE['limits'],'before':before,'after':after,'history':history,'frames':frames,
      'warnings':PROFILE['assumptions']+['Active balance and actuator tracking have not been proven.','Convex CAD envelopes exclude connected assembly neighbours and the proximal 35mm hip bearing region.']}
    (BASE/'outputs'/f'{identifier}.json').write_text(json.dumps(result,ensure_ascii=False),encoding='utf8')
    # Explicit q, qdot and qddot make this a reusable motion-parameter export, not a baked mesh.
    np.savez(BASE/'outputs'/f'{identifier}-parameters.npz',time=output_t,q=output_q,
      qdot=np.gradient(output_q,output_t,axis=0),qddot=np.gradient(np.gradient(output_q,output_t,axis=0),output_t,axis=0),contact=contacts)
    print(identifier,'GEOMETRY',passed,after,flush=True)
    return result

if __name__=='__main__':
    ids=sys.argv[1:] or ['hdm05-02','hdm05-04','hdm05-07','hdm05-01']
    for identifier in ids:process(identifier)
