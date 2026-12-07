from pathlib import Path
import json,numpy as np
from scipy.interpolate import BSpline
from optimize_motion import scalar_metrics,BASE,ACTIVE,PROFILE,M

reports=[]
for path in sorted((BASE/'outputs').glob('hdm05-??.json')):
    data=json.loads(path.read_text(encoding='utf8'))
    times=np.array([f['time'] for f in data['frames']]);q=np.array([f['qpos'] for f in data['frames']])
    factor=data['after']['extraTimeScale'];duration=times[-1]/factor
    nctrl=max(9,min(25,int(np.ceil(duration*3))+3))
    knots=np.r_[np.zeros(4),np.linspace(0,duration,nctrl-2)[1:-1],np.full(4,duration)]
    basis=BSpline(knots,np.eye(nctrl),3)
    controls=np.linalg.lstsq(basis(times/factor),q[:,ACTIVE],rcond=None)[0]
    error=float(np.max(np.abs(basis(times/factor)@controls-q[:,ACTIVE])))
    if error>1e-7:raise RuntimeError('Spline coefficient recovery differs from saved trajectory')
    data['curve']={'degree':3,'knots':knots.tolist(),'controls':controls.tolist(),'active':ACTIVE.tolist(),'timeScale':factor}
    key_times=np.unique(knots)
    key_values=basis(key_times)@controls
    key_slopes=basis.derivative(1)(key_times)@controls/factor
    data['bezier']={str(column):[{'time':float(t*factor),'value':float(value),'slope':float(slope)} for t,value,slope in zip(key_times,key_values[:,i],key_slopes[:,i])] for i,column in enumerate(ACTIVE)}
    dense_t=np.linspace(0,times[-1],int(np.ceil(times[-1]*120))+1)
    dense_q=np.array([np.interp(dense_t,times,q[:,j]) for j in range(16)]).T
    dense_q[:,ACTIVE]=basis(dense_t/factor)@controls
    contact=np.array([data['frames'][min(len(times)-1,int(np.searchsorted(times,t)))]['contact'] for t in dense_t])
    metrics,_=scalar_metrics(dense_t,dense_q,contact)
    limit_excess=0
    for j in range(M.njnt):
        if M.jnt_limited[j]:limit_excess=max(limit_excess,float(np.max(np.maximum(M.jnt_range[j,0]-dense_q[:,j],dense_q[:,j]-M.jnt_range[j,1]))))
    check={**metrics,'maxJointLimitExcessRad':max(0,limit_excess),'splineRecoveryError':error,
      'continuousInterpolation':'C2 cubic B-spline evaluated directly in web, not framewise linear interpolation',
      'collisionModel':'9 convex CAD envelopes, 24 non-neighbour pairs; excludes 35mm hip-bearing assembly regions'}
    data['playbackCheck']=check
    data['passedGeometryChecks']=bool(metrics['maxPenetrationM']<.0002 and metrics['minSelfClearanceM']>=-.0002 and metrics['supportGapMaxM']<.002 and limit_excess<1e-7)
    data['rollingCheckPassed']=bool(metrics['maxLateralSpeedMps']<.035)
    path.write_text(json.dumps(data,ensure_ascii=False),encoding='utf8')
    qdot=np.gradient(q,times,axis=0);qddot=np.gradient(qdot,times,axis=0)
    qdot[:,ACTIVE]=basis.derivative(1)(times/factor)@controls/factor
    qddot[:,ACTIVE]=basis.derivative(2)(times/factor)@controls/factor**2
    np.savez(BASE/'outputs'/f"{data['id']}-parameters.npz",time=times,q=q,qdot=qdot,qddot=qddot,
             contact=np.array([f['contact'] for f in data['frames']]))
    reports.append({'id':data['id'],'passedGeometryChecks':data['passedGeometryChecks'],'rollingCheckPassed':data['rollingCheckPassed'],**check})
    print(data['id'],data['passedGeometryChecks'],data['rollingCheckPassed'],metrics,flush=True)
(BASE/'outputs/validation-summary.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2),encoding='utf8')
