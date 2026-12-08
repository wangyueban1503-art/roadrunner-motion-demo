"""Sourced skating support phases and kneeling tasks -> robot-specific C2 curves."""
from pathlib import Path
import json,time,hashlib,sys
import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import least_squares,minimize,LinearConstraint,Bounds
from scipy.sparse import lil_matrix
from scipy.ndimage import gaussian_filter1d
from pose_feasibility import M,D,fk,WB
import mujoco
BASE=Path(__file__).resolve().parent;LAB=BASE.parent;WEB=LAB/'05-GitHub-Deploy' if (LAB/'05-GitHub-Deploy').exists() else LAB.parent;OUT=WEB/'assets/motions/interactive';ACTIVE=np.array([2,4,5,7,8,9,12,13,14])
(BASE/'outputs').mkdir(exist_ok=True)
lib=json.loads((WEB/'controller/library.json').read_text());idle=next(c for c in lib['clips'] if c['id']==lib['idle']['clip'])['q'][lib['idle']['index']];idle=np.array(idle);idle[[0,1,3,6,10,11,15]]=0
single=np.array(json.loads((BASE/'outputs/single-pose.json').read_text())['q']);single[[0,1]]=0
ground=np.array(json.loads((BASE/'outputs/ground-pose.json').read_text())['q'])
def mirror(q):
 r=q.copy();r[0]=-q[0];r[3]=-q[3];r[5]=-q[5]
 for a,b in [(6,11),(7,12),(8,13),(9,14),(10,15)]:r[a],r[b]=q[b],q[a]
 r[[6,7,11,12]]*=-1;return r
def smoother(u):u=np.clip(u,0,1);return u**3*(10-15*u+6*u*u)
def retime_progress(t,source):
 # Preserve measured lift timing, with a robot-speed-limited C2 phase clock.
 n=12;T=t[-1];kn=np.r_[np.zeros(4),np.linspace(0,T,n-2)[1:-1],np.full(4,T)];n=len(kn)-4;b=BSpline(kn,np.eye(n),3);B=b(t);V=b.derivative(1)(t);A=b.derivative(2)(t)
 lo=np.zeros(n);hi=np.ones(n);hi[:3]=0;lo[-3:]=1;init=np.r_[np.zeros(3),np.linspace(.08,.92,n-6),np.ones(3)]
 H=B.T@B+.01*A.T@A+.001*V.T@V;rhs=B.T@source;diff=np.diff(np.eye(n),axis=0)
 opt=minimize(lambda c:float(c@H@c-2*rhs@c),init,jac=lambda c:2*(H@c-rhs),bounds=Bounds(lo,hi),constraints=[LinearConstraint(diff,0,np.inf),LinearConstraint(V,0,1.5),LinearConstraint(A,-5,5)],method='SLSQP',options={'maxiter':120,'ftol':1e-9})
 if not opt.success:raise RuntimeError('Source clock fit failed: '+opt.message)
 return np.clip(B@opt.x,0,1)
def goal_seed(q,goals):
 q=q.copy()
 for _ in range(5):
  gap=fk(q)[1];b=q.copy();b[5]+=.0001;grad=(fk(b)[1]-gap)/.0001;e=goals-gap;delta=np.clip((e[0]-e[1])/(grad[0]-grad[1]),-.06,.06) if abs(grad[0]-grad[1])>1e-6 else 0
  q[5]+=delta;q[2]+=np.mean(e-grad*delta)
 return q
def make_tasks(kind):
 if kind=='alternate':
  source_path=BASE/'inputs/skating-cycle-120hz.json';source=json.loads(source_path.read_text());frames=source['frames'];ht=np.array([f['time'] for f in frames]);duration=2.8;t=np.linspace(0,duration,169);st=t/duration*1.9
  h=np.array([[f['legs'][s]['foot'][1] for s in [0,1]] for f in frames]);height=np.column_stack([np.interp(st,ht,h[:,s]) for s in [0,1]]);threshold=source['legLength']*.075
  lifts=np.maximum(0,height-threshold);lifts=gaussian_filter1d(lifts,1.3,axis=0);lifts-=lifts.min(axis=1)[:,None];lifts/=np.maximum(.001,lifts.max(axis=0));lifts*=smoother(t/.25)[:,None]*smoother((duration-t)/.25)[:,None]
  gaps=.0019+.032*lifts;pref=np.tile(idle,(len(t),1));pref[:,[9,14]]=-(.30+.53*lifts);pref[:,[8,13]]=-pref[:,[9,14]]*.5;pref[:,5]=.18*(lifts[:,1]-lifts[:,0]);pref[:,[7,12]]=0
  provenance={'name':'HDM05 inline skating','url':'https://resources.mpi-inf.mpg.de/HDM05/others/index.html','license':'CC BY-SA 3.0','sourceTaskFile':str(source_path.relative_to(LAB)).replace('\\','/'),'sha256':hashlib.sha256(source_path.read_bytes()).hexdigest(),'sourceTimeRange':[0,1.9],'adaptation':'Both measured left/right support phases; task amplitude fitted to wheel-leg mechanism; periodic C2 closure.'}
  return t,st,pref,gaps,provenance,True
 if kind.startswith('fold'):
  source_path=BASE/'inputs/skating-cycle-120hz.json';source=json.loads(source_path.read_text());duration=1.6;t=np.linspace(0,duration,97);side=1 if kind=='fold-right' else 0;begin=.3 if side else 1.1;end_source=.825 if side else 1.583
  frames=[f for f in source['frames'] if begin<=f['time']<=end_source];ht=np.array([f['time'] for f in frames]);h=np.array([f['legs'][side]['foot'][1] for f in frames]);peak=int(np.argmax(h));ht=ht[:peak+1];h=np.maximum.accumulate(h[:peak+1]);st=ht[0]+(ht[-1]-ht[0])*smoother(t/duration);u=retime_progress(t,smoother((np.interp(st,ht,h)-h[0])/max(.001,h[-1]-h[0])));target=single if kind=='fold-right' else mirror(single)
  pref=idle+(target-idle)*u[:,None];end=fk(target)[1];start=fk(idle)[1];gaps=start+(end-start)*u[:,None]
  provenance={'name':'HDM05 inline skating single-support task','url':'https://resources.mpi-inf.mpg.de/HDM05/others/index.html','license':'CC BY-SA 3.0','sha256':hashlib.sha256(source_path.read_bytes()).hexdigest(),'sourceTimeRange':[float(st[0]),float(st[-1])],'adaptation':'Measured ankle-lift curve drives entry clock -> stronger bounded folded-knee task and 100mm free-wheel clearance; sides independently fitted. Assumed COM task, no dynamic balance proof.'}
  return t,st,pref,gaps,provenance,False
 source_path=BASE/'inputs/kneeling-120hz.json';source=json.loads(source_path.read_text());ht=np.array([f['time'] for f in source['frames']]);hip=np.array([f['root'][1] for f in source['frames']]);duration=1.8;t=np.linspace(0,duration,109)
 st=(t/duration*.7) if kind=='ground-down' else 4.25+t/duration*.95;level=np.interp(st,ht,hip);level=(level-hip.min())/max(.001,hip.max()-hip.min());u=1-level
 # Preserve source descent/recovery rhythm, while adapting the contact geometry.
 u=np.clip(u,0,1);u[0]=0 if kind=='ground-down' else 1;u[-1]=1 if kind=='ground-down' else 0;u=gaussian_filter1d(u,1);u=(u-u.min())/max(.001,u.max()-u.min());u=smoother(u)
 pref=idle+(ground-idle)*u[:,None];a=fk(idle)[1];b=fk(ground)[1];gaps=a+(b-a)*u[:,None]
 provenance={**source['source'],'sourceTimeRange':[float(st[0]),float(st[-1])],'adaptation':'Human hip-lowering rhythm -> robot body-pitch and bounded leg folding; shell + wheels contact, not copied human knee angles.'}
 return t,st,pref,gaps,provenance,False
def fit(kind):
 started=time.time();t,st,pref,gaps,source,periodic=make_tasks(kind);T=t[-1];n=16
 if periodic:
  knots=np.arange(-3,n+4)*T/n;ext=BSpline(knots,np.eye(n+3),3)
  def matrix(x,der=0):
   e=ext.derivative(der)(x) if der else ext(x);out=np.zeros((len(np.atleast_1d(x)),n))
   for j in range(n+3):out[:,j%n]+=np.atleast_2d(e)[:,j]
   return out
 else:
  knots=np.r_[np.zeros(4),np.linspace(0,T,n-2)[1:-1],np.full(4,T)];n=len(knots)-4;basis=BSpline(knots,np.eye(n),3)
  def matrix(x,der=0):return (basis.derivative(der)(x) if der else basis(x))
 for i in range(len(t)):pref[i]=goal_seed(pref[i],gaps[i])
 controls=np.linalg.lstsq(matrix(t),pref[:,ACTIVE],rcond=None)[0];lo=np.array([-.16,-1.5,-.58,-.2094,-.8377,-.9075,-.2094,-.8377,-.9075]);hi=np.array([.35,1.5,.58,.2094,.8377,.05,.2094,.8377,.05]);controls=np.clip(controls,lo+1e-6,hi-1e-6)
 sample=np.linspace(0,T,60);history=[]
 for iteration in range(3):
  B=matrix(sample);V=matrix(sample,1);A=matrix(sample,2);target=np.column_stack([np.interp(sample,t,pref[:,j]) for j in ACTIVE]);gg=np.column_stack([np.interp(sample,t,gaps[:,s]) for s in [0,1]])
  def residual(x):
   co=x.reshape(n,9);q=B@co;v=V@co;acc=A@co;rows=[]
   for i,tm in enumerate(sample):
    pose=np.zeros(16);pose[ACTIVE]=q[i];floor,gap,clear,wheels,com=fk(pose);dq=np.zeros(16);dq[ACTIVE]=v[i];slip=[]
    for body in WB:
     jac=np.zeros((3,16));mujoco.mj_jacBody(M,D,jac,None,body);axis=D.xmat[body].reshape(3,3)[:,0];slip.append(float(axis@(jac@dq)))
    support=gg[i]<.0021;slip=np.array(slip);relative=slip-slip[support].mean() if support.any() else slip*0
    rows.append(np.r_[(q[i]-target[i])*[8,2,1,1,1,2,1,1,2],(gap-gg[i])*2600,np.maximum(0,.0001-floor)*5000,np.maximum(0,.0006-clear)*2500,np.where(support,relative,0)*100,acc[i]*.012])
   return np.concatenate(rows)
  nr=len(residual(controls.ravel()))//len(sample);sp=lil_matrix((nr*len(sample),n*9),dtype=int)
  for i in range(len(sample)):
   ids=np.flatnonzero(abs(B[i])+abs(V[i])+abs(A[i])>1e-12);sp[i*nr:(i+1)*nr,(ids[:,None]*9+np.arange(9)).ravel()]=1
  opt=least_squares(residual,controls.ravel(),bounds=(np.tile(lo,n),np.tile(hi,n)),jac_sparsity=sp.tocsr(),max_nfev=18,ftol=5e-4,xtol=5e-4,gtol=5e-4,x_scale='jac');controls=opt.x.reshape(n,9)
  dense=np.linspace(0,T,int(T*120)+1);bad=[];minfloor=1;minclear=1;maxerr=0;maxsupport=0
  for tm in dense:
   pose=np.zeros(16);pose[ACTIVE]=matrix([tm])[0]@controls;f,g,c,w,com=fk(pose);task=np.array([np.interp(tm,t,gaps[:,s]) for s in [0,1]]);err=abs(g-task).max();minfloor=min(minfloor,float(f.min()));minclear=min(minclear,float(c.min()));maxerr=max(maxerr,float(err));support=task<.0021
   support_gap=float(abs(g[support]).max()) if support.any() else 0;maxsupport=max(maxsupport,support_gap)
   if f.min()<-.0002 or c.min()<-.0002 or support_gap>.0025 or err>.0025:bad.append(float(tm))
  report={'kind':kind,'minFloorGapM':minfloor,'minSelfClearanceM':minclear,'maxWheelTaskErrorM':maxerr,'maxSupportGapM':maxsupport,'passed':not bad,'sampleRate':120,'periodicC2':periodic,'seconds':time.time()-started};history.append(report);print(report,flush=True)
  if not bad:break
  sample=np.unique(np.r_[sample,bad[::max(1,len(bad)//20)]])
 q=np.zeros((len(t),16));q[:,ACTIVE]=matrix(t)@controls;v=np.zeros_like(q);a=np.zeros_like(q);v[:,ACTIVE]=matrix(t,1)@controls;a[:,ACTIVE]=matrix(t,2)@controls
 actual=[];floors=[];contacts=[]
 for pose,goal in zip(q,gaps):f,g,c,w,com=fk(pose);actual.append(g.tolist());floors.append(f[0]);contacts.append((goal<.0021).tolist())
 curve={'degree':3,'knots':knots.tolist(),'controls':(controls[np.arange(n+3)%n] if periodic else controls).tolist(),'active':ACTIVE.tolist(),'timeScale':1}
 data={'schema':'source-fitted-skill/1','id':kind,'name':{'alternate':'连续左右交替滑行','fold-right':'左轮支撑 · 右腿折起','fold-left':'右轮支撑 · 左腿折起','ground-down':'机身触地跪坐','ground-up':'收腿触地后起身'}[kind],
  'duration':float(T),'times':t.tolist(),'q':q.tolist(),'v':v.tolist(),'a':a.tolist(),'gaps':actual,'gapV':np.gradient(actual,t,axis=0).tolist(),'gapA':np.gradient(np.gradient(actual,t,axis=0),t,axis=0).tolist(),'contact':contacts,'sourceTimes':st.tolist(),'curve':curve,'source':source,'report':report,'fitHistory':history,'shellGaps':floors,'loop':periodic,'validation':'kinematic geometry only; single-wheel balance unverified'}
 robot=json.loads((WEB/'controller/robot.json').read_text());data.update(jointOrder=robot['jointOrder'],robotModelHash=robot['modelHash'])
 (BASE/'outputs'/(kind+'.json')).write_text(json.dumps(data,separators=(',',':')),encoding='utf8')
 (BASE/'outputs'/(kind+'-tasks.json')).write_text(json.dumps({'source':source,'time':t.tolist(),'sourceTime':st.tolist(),'wheelGapTask':gaps.tolist(),'jointPreference':pref.tolist(),'contactIntent':contacts,'method':'Source task timing/amplitude -> bounded robot seed -> whole-clip C2 fitting'},separators=(',',':')),encoding='utf8');return data
if __name__=='__main__':
 results=[fit(x) for x in (sys.argv[1:] or ['alternate','fold-right','fold-left','ground-down','ground-up'])]
 paths=[BASE/'outputs'/(x+'.json') for x in ['alternate','fold-right','fold-left','ground-down','ground-up']]
 if all(p.exists() for p in paths):
  clips=[json.loads(p.read_text()) for p in paths];(WEB/'controller/skills.json').write_text(json.dumps({**{'robotModelHash': '6e4548e4949614c2c00d62055f25036b14fb3e907986d9c81a7e7d912eef8b9b', 'modes': {'alternate': {'key': 'R', 'loop': True, 'clip': 'alternate'}, 'balance': {'key': 'T', 'swapKey': 'Y', 'hold': True, 'clips': ['fold-right', 'fold-left']}, 'ground': {'key': 'G', 'hold': True, 'enter': 'ground-down', 'exit': 'ground-up', 'contact': 'shell and both wheels'}}},'schema':'fitted-interactive-skills/1','clips':clips,'phaseSource':'HDM05 real skating support + Quaternius kneeling tasks'},separators=(',',':')),encoding='utf8')
