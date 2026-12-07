"""Whole-clip C2 fitting after source-task IK, using the baseline method's constraints."""
from pathlib import Path
import json,sys,time
import numpy as np
import mujoco
from scipy.interpolate import BSpline
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.integrate import cumulative_trapezoid
import build_references as B

ACTIVE=np.array([i for i in range(16) if i not in [10,15]])
def fit(kind):
    path=B.OUT/f'{kind}-reference.json';seed_path=B.OUT/f'{kind}-source-task-seed.json'
    clip=json.loads((seed_path if seed_path.exists() else path).read_text());t=np.array(clip['time']);seed=np.array(clip['q']);contacts=np.array(clip['contact'],dtype=bool)
    if not seed_path.exists():seed_path.write_text(json.dumps(clip),encoding='utf8')
    duration=t[-1];nctrl=min(29,max(13,int(duration*6)+3))
    knots=np.r_[np.zeros(4),np.linspace(0,duration,nctrl-2)[1:-1],np.full(4,duration)]
    basis=BSpline(knots,np.eye(nctrl),3);controls=np.linalg.lstsq(basis(t),seed[:,ACTIVE],rcond=None)[0]
    low=np.r_[-.4,-.5,-.1,-.5,-.6,-.6,-2.094,-.209,-.838,-.907,-2.094,-.209,-.838,-.907]
    high=np.r_[.4,.5,.3,.5,.6,.6,2.094,.209,.838,.907,2.094,.209,.838,.907]
    controls=np.clip(controls,low+1e-7,high-1e-7)
    target_wheel=np.array([B.geometry(q)[0] for q in seed]);target_com=np.array([B.geometry(q)[1] for q in seed])
    started=time.time();history=[]
    sample_times=np.linspace(0,duration,max(48,nctrl*2))
    for round_id in range(2):
        BT=basis(sample_times);BV=basis.derivative(1)(sample_times);BA=basis.derivative(2)(sample_times)
        target=np.array([np.interp(sample_times,t,seed[:,j]) for j in ACTIVE]).T
        tw=np.array([[np.interp(sample_times,t,target_wheel[:,s,k]) for k in range(3)] for s in [0,1]]).transpose(2,0,1)
        tc=np.array([np.interp(sample_times,t,target_com[:,k]) for k in range(3)]).T
        c=contacts[np.minimum(len(t)-1,np.searchsorted(t,sample_times))]
        def residual(x):
            co=x.reshape(nctrl,len(ACTIVE));poses=BT@co;vel=BV@co;acc=BA@co;result=[]
            for i,values in enumerate(poses):
                q=np.zeros(16);q[ACTIVE]=values
                w,com,gap,floor,clear=B.geometry(q)
                intent=c[i]
                full_velocity=np.zeros(16);full_velocity[ACTIVE]=vel[i];slip=[]
                for side,body in enumerate(B.W):
                    jac=np.zeros((3,B.M.nv));mujoco.mj_jacBody(B.M,B.D,jac,None,body)
                    axis=B.D.xmat[body].reshape(3,3)[:,0]
                    slip.append(float(np.dot(jac@full_velocity,axis)) if intent[side] else 0)
                result.append(np.r_[(values-target[i])*np.r_[5,5,3,1,1,.7,.6,.8,.8,1.2,.6,.8,.8,1.2],
                  acc[i]*.015,(w-tw[i]).ravel()*5,(com[:2]-tc[i,:2])*25,
                  np.where(intent,gap-.0003,0)*2500,np.maximum(0,-floor+.0001)*5000,
                  np.maximum(0,.001-clear)*2500,np.maximum(0,np.abs(vel[i,6:])-6)*.1,np.array(slip)*150])
            return np.concatenate(result)
        rows=len(residual(controls.ravel()))//len(sample_times)
        sparse=lil_matrix((len(sample_times)*rows,nctrl*len(ACTIVE)),dtype=int)
        for i in range(len(sample_times)):
            support=np.flatnonzero(abs(BT[i])+abs(BV[i])+abs(BA[i])>1e-12)
            cols=(support[:,None]*len(ACTIVE)+np.arange(len(ACTIVE))).ravel();sparse[i*rows:(i+1)*rows,cols]=1
        solved=least_squares(residual,controls.ravel(),bounds=(np.tile(low,nctrl),np.tile(high,nctrl)),jac_sparsity=sparse.tocsr(),
             max_nfev=55,ftol=3e-4,xtol=3e-4,gtol=3e-4,x_scale='jac')
        controls=solved.x.reshape(nctrl,len(ACTIVE))
        dense_t=np.linspace(0,duration,int(duration*120)+1);dense_q=np.zeros((len(dense_t),16));dense_q[:,ACTIVE]=basis(dense_t)@controls
        audit=[];bad=[]
        for tm,q in zip(dense_t,dense_q):
            wheel,com,gap,floor,clear=B.geometry(q);intent=contacts[min(len(t)-1,np.searchsorted(t,tm))]
            maxgap=float(np.abs(gap[intent]).max()) if intent.any() else 0
            audit.append({'time':float(tm),'floor':float(floor.min()),'clearance':float(clear.min()),'supportGap':maxgap})
            if floor.min()<-.0002 or clear.min()<-.0002 or maxgap>.002:bad.append(tm)
        history.append({'round':round_id,'minFloorGapM':min(a['floor'] for a in audit),'maxSupportGapM':max(a['supportGap'] for a in audit),'samples':len(audit)})
        print(kind,history[-1],flush=True)
        if not bad:break
        sample_times=np.unique(np.r_[sample_times,bad[::max(1,len(bad)//20)]])
    result_q=np.zeros_like(seed);result_q[:,ACTIVE]=basis(t)@controls
    wheels=np.array([B.geometry(q)[0] for q in result_q]);v=np.gradient(wheels,t,axis=0)
    for side,index in enumerate([10,15]):
        omega=[]
        for q,velocity in zip(result_q,v[:,side]):
            B.geometry(q);axis=B.D.xmat[B.W[side]].reshape(3,3)[:,0];tangent=np.cross(axis,[0,0,1]);tangent/=np.linalg.norm(tangent)
            omega.append(float(np.dot(velocity,tangent)/.05))
        result_q[:,index]=cumulative_trapezoid(omega,t,initial=0)
    curve={'degree':3,'knots':knots.tolist(),'controls':controls.tolist(),'active':ACTIVE.tolist(),'timeScale':1}
    keys=np.unique(knots);values=basis(keys)@controls;slopes=basis.derivative(1)(keys)@controls
    clip['curve']=curve;clip['bezier']={str(col):[{'time':float(tm),'value':float(val),'slope':float(slope)} for tm,val,slope in zip(keys,values[:,i],slopes[:,i])] for i,col in enumerate(ACTIVE)}
    clip['q']=result_q.tolist();clip['fitHistory']=history;clip['fitAudit120Hz']=audit
    if 'humanFeatures' not in clip:
        human=json.loads((B.BASE/'sources'/('skating-features.json' if kind=='single' else 'jump-features.json')).read_text())
        features=[]
        for source_time in clip['sourceTime']:
            idx=min(len(human['frames'])-1,max(0,int(round(source_time*human['fps']))));frame=human['frames'][idx]
            before=human['frames'][max(0,idx-1)];after=human['frames'][min(len(human['frames'])-1,idx+1)];dt=max(1/human['fps'],after['time']-before['time'])
            features.append({'sourceTime':source_time,'root':frame['root'],'hipKneeAnkle':frame['legs'],'supportIntent':frame['contact'],
              'rootVelocity':((np.array(after['root'])-np.array(before['root']))/dt).tolist(),
              'ankleVelocity':[((np.array(after['legs'][s]['foot'])-np.array(before['legs'][s]['foot']))/dt).tolist() for s in [0,1]],'skateDirections':frame['skateDirections']})
        clip['humanFeatures']=features
    clip['method']='source-task decomposition -> robot-specific IK seed -> whole-clip C2 spline fit -> native geometry audit -> separate torque controller'
    clip['fitSeconds']=time.time()-started;clip['audit']=[]
    for tm,q,intent in zip(t,result_q,contacts):
        w,com,gap,floor,clear=B.geometry(q)
        clip['audit'].append({'time':float(tm),'contact':intent.tolist(),'gaps':gap.tolist(),'floor':float(floor.min()),'clearance':float(clear.min()),'com':com.tolist()})
    path.write_text(json.dumps(clip),encoding='utf8')
    velocity=np.gradient(result_q,t,axis=0);acceleration=np.gradient(velocity,t,axis=0)
    velocity[:,ACTIVE]=basis.derivative(1)(t)@controls;acceleration[:,ACTIVE]=basis.derivative(2)(t)@controls
    np.savez(B.OUT/f'{kind}-parameters.npz',time=t,q=result_q,qdot=velocity,qddot=acceleration,contact=contacts)

if __name__=='__main__':
    for kind in sys.argv[1:] or ['crouch','single','jump']:fit(kind)
