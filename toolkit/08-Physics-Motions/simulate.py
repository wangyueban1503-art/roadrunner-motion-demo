"""Torque-only whole-body QP tracking in MuJoCo, with recorded actual states.

No base drives, pose overwrite, external wrench or orientation limit is used.
This is an experimental controller for assumed inertials, not a factory policy.
"""
from pathlib import Path
import argparse,json,time
import numpy as np
import scipy.sparse as sp
import mujoco,osqp
from scipy.interpolate import BSpline

BASE=Path(__file__).resolve().parent
parser=argparse.ArgumentParser();parser.add_argument('motion',choices=['crouch','single','jump']);parser.add_argument('--seconds',type=float);parser.add_argument('--controller',choices=['qp','lqr'],default='lqr');parser.add_argument('--push-acceleration','--hop-force',dest='push_acceleration',type=float,default=50,help='Experimental upward acceleration task in m/s^2; motor torque limits still apply');args=parser.parse_args()
ref=json.loads((BASE/'outputs'/f'{args.motion}-reference.json').read_text())
m=mujoco.MjModel.from_xml_path(str(BASE/'Roadrunner-Physics.xml'));d=mujoco.MjData(m);rd=mujoco.MjData(m)
ts=np.array(ref['time']);qs=np.array(ref['q']);qvs=np.gradient(qs,ts,axis=0);qas=np.gradient(qvs,ts,axis=0)
reference_curve=ref.get('curve');reference_spline=BSpline(reference_curve['knots'],reference_curve['controls'],3) if reference_curve else None
torso=m.body('01_Drum_shell_and_hip_frame').id;wbody=[m.body(s+'_05_Wheel').id for s in ['L','R']]
wgeom=[m.geom(s+'_tire_contact').id for s in ['L','R']];ground=m.geom('ground').id
columns=np.array([m.jnt_qposadr[m.actuator_trnid[a,0]] for a in range(m.nu)])
S=np.eye(m.nv)[:,columns];mass=m.body_mass.sum();limits=np.array([m.actuator_ctrlrange[a,1] for a in range(m.nu)])
d.qpos[:]=qs[0];d.qvel[:]=qvs[0]*0;mujoco.mj_forward(m,d)
local_lqr=None
if args.controller=='lqr':
    from lqr import LocalLQR
    local_lqr=LocalLQR(m);d.qpos[:]=local_lqr.update(qs[0]);mujoco.mj_forward(m,d)
duration=min(args.seconds or ts[-1],ts[-1]);step_count=int(duration/m.opt.timestep)
frames=[];qp_failures=0;saturated=0;max_tilt=0;min_height=99;max_torque=np.zeros(m.nu);max_force=0
statuses={};started=time.time();last_J=None;ctrl=np.zeros(m.nu);leg_errors=[];actual_flight=[];wheel_heights=[];nonwheel_contacts=0
gain_schedule=[]
has_flown=False;has_landed=False
flight_started=None
air_runs=[];air_run=0;maximum_air_clearance=0;single_support_steps=0
max_limit_excess=0;max_leg_speed=0;max_wheel_speed=0;min_contact_distance=0
limited=np.flatnonzero(m.jnt_limited);limited_addresses=m.jnt_qposadr[limited]
def wheel_gaps():
    return np.array([mujoco.mj_geomDistance(m,d,ground,g,.5,None) for g in wgeom])
flight_indices=np.flatnonzero(np.sum(ref['contact'],axis=1)==0)
takeoff=ts[flight_indices[0]] if len(flight_indices) else 99
landing=ts[flight_indices[-1]] if len(flight_indices) else 99
def sample(array,t):return np.array([np.interp(t,ts,array[:,i]) for i in range(array.shape[1])])
def contact_state():
    force=np.zeros(2);other=False
    for i in range(d.ncon):
        c=d.contact[i];ids={c.geom1,c.geom2}
        if ground not in ids:continue
        vec=np.zeros(6);mujoco.mj_contactForce(m,d,i,vec)
        if c.geom1 in wgeom or c.geom2 in wgeom:force[wgeom.index(c.geom1 if c.geom1 in wgeom else c.geom2)]+=max(0,vec[0])
        elif vec[0]>.1:other=True
    return force,other

def solve_control(t,target,targetv,targeta,push_acc=None):
    global qp_failures,last_J
    planned=np.array(ref['contact'][min(len(ts)-1,int(np.searchsorted(ts,t)))],dtype=bool)
    if push_acc is not None:planned[:]=True
    force,_=contact_state();centers=d.xpos[wbody].copy()
    contact=[i for i in range(2) if planned[i] and centers[i,2]<.075]
    if not planned.any():contact=[]
    nc=len(contact);n=m.nv+m.nu+3*nc
    M=np.zeros((m.nv,m.nv));mujoco.mj_fullM(m,M,d.qM)
    target_acc=targeta+60*(target-d.qpos)+14*(targetv-d.qvel)
    target_acc[:2]=targeta[:2]+6*(target[:2]-d.qpos[:2])+5*(targetv[:2]-d.qvel[:2])
    target_acc[3:6]=targeta[3:6]+100*(target[3:6]-d.qpos[3:6])+22*(targetv[3:6]-d.qvel[3:6])
    target_acc[[10,15]]=8*(targetv[[10,15]]-d.qvel[[10,15]])
    weights=np.r_[.05,.05,2,2,7,7,np.ones(10)]
    weights[[10,15]]=.02
    if push_acc is not None:
        weights[6:]=.03;weights[4:6]=100
    objective=np.zeros((m.nv,n));objective[:,:m.nv]=np.diag(weights)
    desired=weights*target_acc
    Jcom=np.zeros((3,m.nv));mujoco.mj_jacSubtreeCom(m,d,Jcom,torso)
    rd.qpos[:]=target;rd.qvel[:]=targetv;mujoco.mj_forward(m,rd)
    desired_com=rd.subtree_com[torso].copy()
    if nc:desired_com[:2]=centers[contact,:2].mean(axis=0)
    comv=Jcom@d.qvel
    acc_com=50*(desired_com-d.subtree_com[torso])+14*(Jcom@targetv-comv)
    if push_acc is not None:acc_com[2]=push_acc
    if not nc:acc_com[2]=-9.81
    task_weights=np.array([50,50,1000]) if push_acc is not None else np.array([18,18,10])
    task=np.zeros((3,n));task[:,:m.nv]=Jcom*task_weights[:,None]
    Aobj=np.vstack([objective,task]);bobj=np.r_[desired,acc_com*task_weights]
    P=2*(Aobj.T@Aobj)+np.diag(np.r_[np.full(m.nv,1e-5),np.full(m.nu,.0005),np.full(3*nc,.00005)])
    lin=-2*Aobj.T@bobj
    J=[];contact_rhs=[]
    for side in contact:
        center=centers[side];axis=d.xmat[wbody[side]].reshape(3,3)[:,0]
        radial=np.array([0,0,1.])-axis*axis[2];radial/=max(np.linalg.norm(radial),1e-8)
        point=center-.05*radial-.009*np.sign(axis[2])*axis
        jac=np.zeros((3,m.nv));jacdot=np.zeros_like(jac)
        mujoco.mj_jac(m,d,jac,None,point,wbody[side]);mujoco.mj_jacDot(m,d,jacdot,None,point,wbody[side])
        rhs=-jacdot@d.qvel-25*(jac@d.qvel);rhs[2]-=800*point[2]
        J.append(jac);contact_rhs.extend(rhs)
    J=np.vstack(J) if J else np.zeros((0,m.nv))
    dynamics=np.zeros((m.nv,n));dynamics[:,:m.nv]=M;dynamics[:,m.nv:m.nv+m.nu]=-S
    if nc:dynamics[:,m.nv+m.nu:]=-J.T
    lower=list(-d.qfrc_bias+d.qfrc_passive);upper=lower.copy();rows=[dynamics]
    if nc:
        contact_row=np.zeros((3*nc,n));contact_row[:,:m.nv]=J
        rows.append(contact_row);lower+=contact_rhs;upper+=contact_rhs
    # Joint torques, unilateral normal forces, and a friction pyramid.
    bound=np.eye(n);lo=np.r_[np.full(m.nv,-500),-limits,np.tile([-mass*20,-mass*20,0],nc)]
    hi=np.r_[np.full(m.nv,500),limits,np.tile([mass*20,mass*20,mass*50],nc)]
    rows.append(bound);lower.extend(lo);upper.extend(hi)
    for i in range(nc):
        friction=np.zeros((4,n));j=m.nv+m.nu+i*3
        friction[0,j]=friction[1,j+1]=1;friction[2,j]=friction[3,j+1]=-1;friction[:,j+2]=-.8
        rows.append(friction);lower.extend([-np.inf]*4);upper.extend([0]*4)
    A=np.vstack(rows)
    solver=osqp.OSQP();solver.setup(P=sp.csc_matrix(np.triu(P)),q=lin,A=sp.csc_matrix(A),l=np.array(lower),u=np.array(upper),verbose=False,
      eps_abs=2e-4,eps_rel=2e-4,max_iter=1200,polishing=False)
    result=solver.solve(raise_error=False);status=result.info.status;statuses[status]=statuses.get(status,0)+1
    if result.x is None or result.info.status_val not in [1,2]:
        qp_failures+=1
        return np.clip(20*(target[columns]-d.qpos[columns])+1.2*(targetv[columns]-d.qvel[columns]),-limits,limits)
    return np.clip(result.x[m.nv:m.nv+m.nu],-limits,limits)

initial=d.qpos.copy();initial_quat=d.xquat[torso];initial_force,_=contact_state()
frames.append({'time':0.,'qpos':initial.tolist(),'sourceTime':ref['sourceTime'][0],
 'position':[initial[0],initial[2],-initial[1]],'rotation':[initial_quat[1],initial_quat[3],-initial_quat[2],initial_quat[0]],
 'angles':[initial[[7,8,9]].tolist(),initial[[12,13,14]].tolist()],'steering':initial[[6,11]].tolist(),'wheels':initial[[10,15]].tolist(),
 'feet':[[p[0],p[2],-p[1]] for p in d.xpos[wbody]],'contact':(initial_force>mass*9.81*.01).tolist(),'sourceContact':ref['contact'][0],
 'normalForce':initial_force.tolist(),'torque':np.zeros(m.nu).tolist(),'error':0.})
for step in range(step_count):
    t=step*m.opt.timestep;target=sample(qs,t);targetv=sample(qvs,t);targeta=sample(qas,t)
    if reference_spline:
        active=reference_curve['active'];target[active]=reference_spline(t);targetv[active]=reference_spline.derivative(1)(t);targeta[active]=reference_spline.derivative(2)(t)
    if local_lqr:
        hop_active=args.motion=='jump' and takeoff-.12<t<landing+.04
        if step%(20 if args.motion=='single' else 100)==0 and not hop_active:
            local_lqr.update(qs[0] if has_landed else target)
            gain_schedule.append({'time':float(t),'K':local_lqr.K.ravel().tolist(),'equilibrium':local_lqr.eq.tolist(),'feedforward':local_lqr.tau.tolist()})
        force_now,_=contact_state()
        if args.motion=='jump' and not has_flown and t>takeoff-.1 and np.sum(force_now)<mass*9.81*.1 and wheel_gaps().min()>.002:
            has_flown=True;flight_started=t
        if has_flown and not has_landed and t-flight_started>.05 and np.sum(force_now)>mass*9.81*.2:
            has_landed=True;local_lqr.update(qs[0])
        if args.motion=='jump' and has_flown and not has_landed:
            flight_target=target.copy();flight_velocity=targetv.copy()
            for a,b in [(6,11),(7,12)]:flight_target[[a,b]]=0;flight_velocity[[a,b]]=0
            for a,b in [(8,13),(9,14)]:flight_target[[a,b]]=np.mean(target[[a,b]]);flight_velocity[[a,b]]=np.mean(targetv[[a,b]])
            tuck=min(.85,float(np.max(qs[flight_indices][:,[9,14]])))
            tuck_blend=np.clip((t-flight_started-.10)/.08,0,1)
            flight_target[[9,14]]=(1-tuck_blend)*tuck+tuck_blend*qs[0,[9,14]].mean()
            flight_target[[8,13]]=-flight_target[[9,14]]*.5
            flight_velocity[[8,9,13,14]]=0
            ctrl=np.clip(10*(flight_target[columns]-d.qpos[columns])+.6*(flight_velocity[columns]-d.qvel[columns]),-limits,limits)
            for side,offset in enumerate([0,5]):
                ctrl[offset+4]=np.clip(.8*d.qpos[4]+.12*d.qvel[4],-.5,.5)
                ctrl[offset+1]+= .4*d.qpos[5]+.08*d.qvel[5]
            ctrl=np.clip(ctrl,-limits,limits)
        elif args.motion=='jump' and has_landed:
            ctrl=local_lqr.control(d.qpos,d.qvel,qs[0],np.zeros(16))
        else:
            tv=targetv.copy();temp=d.qpos.copy();tempv=d.qvel.copy()
            if hop_active:temp[2]=local_lqr.eq[2];tempv[2]=tv[2]
            ctrl=local_lqr.control(temp,tempv,target,tv)
            if hop_active:
                push=args.push_acceleration*(np.sin(np.pi*np.clip((t-(takeoff-.12))/.24,0,1)) if t<takeoff else .7)
                if t<takeoff+.2 and not has_flown:
                    balance=ctrl.copy();ctrl=d.qfrc_bias[columns].copy()-d.qfrc_passive[columns]
                    for body in wbody:
                        jac=np.zeros((3,m.nv));mujoco.mj_jacBody(m,d,jac,None,body)
                        ctrl-=jac[2,columns]*mass*(9.81+push)/2
                    ctrl[[4,9]]=balance[[4,9]]
                    ctrl=np.clip(ctrl,-limits,limits)
    elif step%4==0:ctrl=solve_control(t,target,targetv,targeta)
    d.ctrl[:]=ctrl;mujoco.mj_step(m,d);mujoco.mj_forward(m,d)
    max_torque=np.maximum(max_torque,np.abs(ctrl));saturated+=int(np.any(np.abs(ctrl)>limits*.98))
    max_limit_excess=max(max_limit_excess,float(np.maximum(m.jnt_range[limited,0]-d.qpos[limited_addresses],d.qpos[limited_addresses]-m.jnt_range[limited,1]).max()))
    max_leg_speed=max(max_leg_speed,float(np.abs(d.qvel[[6,7,8,9,11,12,13,14]]).max()));max_wheel_speed=max(max_wheel_speed,float(np.abs(d.qvel[[10,15]]).max()))
    if d.ncon:min_contact_distance=min(min_contact_distance,float(min(c.dist for c in d.contact)))
    tilt=float(np.linalg.norm(d.qpos[4:6]));height=float(d.xpos[torso,2]+.255)
    max_tilt=max(max_tilt,tilt);min_height=min(min_height,height)
    leg_errors.append(float(np.sqrt(np.mean((target[[6,7,8,9,11,12,13,14]]-d.qpos[[6,7,8,9,11,12,13,14]])**2))))
    force,other=contact_state();nonwheel_contacts+=int(other);max_force=max(max_force,float(force.max()))
    gaps=wheel_gaps();is_air=bool(np.all(force<mass*9.81*.01) and gaps.min()>.002)
    actual_flight.append(is_air);wheel_heights.append(d.xpos[wbody,2].copy())
    maximum_air_clearance=max(maximum_air_clearance,float(gaps.min()))
    if is_air:air_run+=1
    else:air_runs.append(air_run);air_run=0
    single_support_steps+=int(sum(force>mass*9.81*.03)==1 and gaps.max()>.003)
    if (step+1)%8==0 or step==step_count-1:
        q=d.qpos.copy();quat=d.xquat[torso];support=force>mass*9.81*.01
        frames.append({'time':float(d.time),'qpos':q.tolist(),'position':[float(q[0]),float(q[2]),float(-q[1])],
          'rotation':[float(quat[1]),float(quat[3]),float(-quat[2]),float(quat[0])],
          'angles':[q[[7,8,9]].tolist(),q[[12,13,14]].tolist()],'steering':q[[6,11]].tolist(),'wheels':q[[10,15]].tolist(),
          'feet':[[float(p[0]),float(p[2]),float(-p[1])] for p in d.xpos[wbody]],'contact':support.tolist(),'sourceContact':ref['contact'][min(len(ts)-1,int(np.searchsorted(ts,t)))],
          'normalForce':force.tolist(),'torque':ctrl.tolist(),'error':leg_errors[-1]})
    if not np.all(np.isfinite(d.qpos)) or tilt>1.0 or height<.11 or max_limit_excess>.08 or max_leg_speed>30:break
elapsed=float(d.time);heights=np.array(wheel_heights)
success=elapsed>=duration-.01 and max_tilt<.45 and min_height>.16 and qp_failures<max(5,step_count//20) and max_limit_excess<.03 and nonwheel_contacts==0
longest_air=max(air_runs+[air_run],default=0)*m.opt.timestep
if args.motion=='jump':success=success and longest_air>.04 and maximum_air_clearance>.005 and has_landed
if args.motion=='single':success=success and single_support_steps*m.opt.timestep>.08
report={'engine':'MuJoCo '+mujoco.__version__,'controller':'floating-base whole-body inverse-dynamics QP; 125 Hz, 500 Hz engine',
  'source':ref['humanSource'],'motion':args.motion,'durationRequested':duration,'durationSimulated':float(elapsed),
  'maxTiltRad':max_tilt,'minTorsoComApproxHeightM':min_height,'meanJointTrackingRmseRad':float(np.mean(leg_errors)),
  'maxJointTrackingRmseRad':max(leg_errors),'maxTorquesNm':max_torque.tolist(),'torqueSaturationFraction':saturated/(step+1),
  'qpFailures':qp_failures,'qpStatuses':statuses,'nonWheelGroundContactSteps':nonwheel_contacts,'actualFlightSeconds':sum(actual_flight)*m.opt.timestep,
  'minWheelCenterHeightM':float(heights.min()),'maxWheelCenterHeightM':float(heights.max()),'peakGroundNormalForceN':max_force,
  'shortHorizonTrackingPassed':bool(success),'balanceValidated':False,'factoryParametersVerified':False,
  'baseDrives':False,'baseAngleLimits':False,'externalWrenches':False,'perStepPoseOverwrite':False,
  'wallSeconds':time.time()-started,'assumptions':'2.44kg reconstructed demo inertials, 4Nm leg/1Nm wheel budgets, friction .8 QP/1.1 engine; not manufacturer ratings'}
if local_lqr:report.update(controller='MuJoCo transition-FD local LQR, equilibrium updated at 5Hz, 500Hz torque feedback',gainUpdates=local_lqr.updates,gainFailures=local_lqr.failures,equilibriumAccelerationResidual=local_lqr.last_equilibrium_error)
report.update(longestFlightSeconds=longest_air,maxBothWheelClearanceM=maximum_air_clearance,singleSupportSeconds=single_support_steps*m.opt.timestep,landedAfterFlight=has_landed)
report.update(maxMechanicalLimitExcessRad=max_limit_excess,maxLegJointSpeedRadPerSec=max_leg_speed,maxWheelSpeedRadPerSec=max_wheel_speed,minEngineContactDistanceM=min_contact_distance,
              upwardAccelerationTaskMps2=args.push_acceleration,tireContact={'solref':[.006,1],'solimp':[.95,.99,.001],'marginM':.0005})
if args.motion=='jump':report['controller']='Phase control from mocap: local LQR stance, Jacobian normal-force takeoff, joint/reaction-wheel flight control, local LQR landing; 500Hz engine'
result={'schema':'robot-physical-rollout/1','id':'physics-'+args.motion,'duration':float(elapsed),'fps':1/(m.opt.timestep*8),
 'jointOrder':json.loads((BASE.parent/'07-Retarget-Pipeline/model/robot-profile.json').read_text())['jointOrder'],
 'frames':frames,'validation':'torque-physics-experimental','physicsReport':report,'source':ref['humanSource'],'gainSchedule':gain_schedule}
(BASE/'outputs'/f'{args.motion}-physics.json').write_text(json.dumps(result),encoding='utf8')
(BASE/'outputs'/f'{args.motion}-{args.controller}-trial.json').write_text(json.dumps(result),encoding='utf8')
print(json.dumps(report,indent=2),flush=True)
