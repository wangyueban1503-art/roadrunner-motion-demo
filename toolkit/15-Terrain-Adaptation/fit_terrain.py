"""Robot task-space terrain references; native geometry, never human bone copying."""
from pathlib import Path
import json,sys,hashlib,gzip
import numpy as np,mujoco
from scipy.optimize import least_squares
from scipy.interpolate import CubicSpline
BASE=Path(__file__).resolve().parent;LAB=BASE.parent;WEB=LAB/'05-GitHub-Deploy' if (LAB/'05-GitHub-Deploy').exists() else LAB.parent;OUT=BASE/'outputs'
robot=json.loads((WEB/'controller/robot.json').read_text(encoding="utf8"));lib=json.loads((WEB/'controller/library.json').read_text(encoding="utf8"))
M=mujoco.MjModel.from_xml_path(str(LAB/'07-Retarget-Pipeline/model/Roadrunner-Shared.xml'));D=mujoco.MjData(M)
WB=[M.body(s+'_05_Wheel').id for s in ['L','R']];H=[M.geom(f'hull_{i:02d}').id for i in range(9)];P=json.loads((LAB/'07-Retarget-Pipeline/model/robot-profile.json').read_text(encoding="utf8"));PAIRS=[(H[a],H[b]) for a,b in P['collisionPairs']]
idle=np.array(next(c for c in lib['clips'] if c['id']==lib['idle']['clip'])['q'][lib['idle']['index']]);idle[[0,1,3,6,10,11,15]]=0
ACTIVE=np.array([2,4,5,7,8,9,12,13,14]);LO=np.array([-1.5,-.7,-.65,-.1994,-.8277,-.89,-.1994,-.8277,-.89]);HI=np.array([1.5,.7,.65,.1994,.8277,.89,.1994,.8277,.89])
def smooth(t):t=np.clip(t,0,1);return t**3*(10-15*t+6*t*t)
def fk(q):
 D.qpos[:]=q;mujoco.mj_kinematics(M,D);mujoco.mj_comPos(M,D)
 return D.xpos[WB].copy(),D.xmat[WB].reshape(2,3,3)[:,:,0].copy(),D.subtree_com[1].copy()
def field(scene,x,y):
 d=FIELDS[scene];n=d['n'];a=(min(4,max(-4,x))+4)/8*(n-1);b=(-min(4,max(-4,y))+4)/8*(n-1);i=min(n-2,int(a));j=min(n-2,int(b));u=a-i;v=b-j;g=d['array'];return (1-v)*((1-u)*g[j,i]+u*g[j,i+1])+v*((1-u)*g[j+1,i]+u*g[j+1,i+1])
def height(scene,x,y):
 if scene=='flat-ground':
  if abs(y)<=.32:
   for left,right,h in [(2.46,2.92,.084),(2.06,2.46,.056),(1.66,2.06,.028)]:
    if left<=x<=right:return h
  return 0.
 return float(field(scene,x,y))
def surface(scene,x,y):
 h=height(scene,x,y);eps=.01;grad=np.array([(height(scene,x+eps,y)-height(scene,x-eps,y))/(2*eps),(height(scene,x,y+eps)-height(scene,x,y-eps))/(2*eps)]) if scene!='flat-ground' else np.zeros(2);n=np.r_[-grad,1.];n/=np.linalg.norm(n);return h,n
FIELDS={}
for p in OUT.glob('*.json'):
 if p.stem in ['flat-ground','hilly-terrain','obstacle-park','sandy-beach','urban-sidewalk']:
  d=json.loads(p.read_text(encoding="utf8"));d['array']=np.array(d['grid']).reshape(d['n'],d['n']);FIELDS[p.stem]=d
def fit_pose(seed,xy,yaw,feet,gaps,scene,bank=0,pitch=0):
 q=seed.copy();q[0:2]=xy;q[3]=yaw;q[6]=q[11]=0;target=np.array(feet);pref=idle[ACTIVE].copy();pref[1]=pitch;pref[2]=bank
 def residual(a):
  q[ACTIVE]=a;w,axes,com=fk(q);vertical=[]
  for i in range(2):
   h,n=surface(scene,*target[i]);rad=robot['wheels'][i]['radius']*np.sqrt(max(0,1-(axes[i]@n)**2))+robot['wheels'][i]['halfWidth']*abs(axes[i]@n)
   vertical.append((w[i,2]-h)*n[2]-rad-gaps[i])
  return np.r_[((w[:,:2]-target)*900).ravel(),np.array(vertical)*1600,(a-pref)*[.05,1,1,.2,.2,.2,.2,.2,.2]]
 opt=least_squares(residual,np.clip(q[ACTIVE],LO+1e-7,HI-1e-7),bounds=(LO,HI),max_nfev=25,ftol=1e-7,xtol=1e-7,gtol=1e-7)
 q[ACTIVE]=opt.x;return q,float(np.max(abs(residual(opt.x)[:6])))
def stair_tasks(descend=False):
 # Each riser: roll approach -> left swing -> transfer -> right swing.
 points=[];time=0.;feet=np.array([[1.40,-.112],[1.40,.112]]);last=np.zeros(2)
 if descend:feet[:,0]=2.80;feet[:,1]*=-1
 source=json.loads((BASE/'inputs/stair-source-tasks.json').read_text(encoding='utf8'))['clips'][1 if descend else 0];st=np.array(source['times'])/source['duration'];stance=source['stanceFraction'];lift=np.array(source['legs'][0]['swingLift01']);su=np.linspace(0,1,121);peak=st[np.argmax(lift)];end=float(st[np.where(lift>1e-4)[0][-1]]) if descend else 1.;clock=np.where(su<=.5,stance+(peak-stance)*smooth(su*2),peak+(end-peak)*smooth((su-.5)*2));source_lift=np.interp(clock,st,lift);source_lift*=np.sin(np.pi*su)**2;source_lift/=max(.001,source_lift.max())
 def segment(target,dur,swing=-1):
  nonlocal time,feet
  start=feet.copy();steps=int(round(dur*60))
  for j in range(steps):
   u=j/steps;s=smooth(u);p=start+(target-start)*s;g=np.array([.0015,.0015]);phase='rolling'
   if swing>=0:
    # Clear stair vertical face before crossing; source-scaled swing envelope.
    start_h=height('flat-ground',*start[swing]);end_h=height('flat-ground',*target[swing]);g[swing]+=.085*np.interp(u,su,source_lift)+(1-s)*start_h+s*end_h-height('flat-ground',*p[swing]);phase=('left' if swing==0 else 'right')+'Swing'
   xy=p.mean(axis=0);xy[1]+=(.018 if swing==1 else -.018 if swing==0 else 0)*np.sin(np.pi*s)**2
   points.append((time+j/60,xy,np.pi/2 if not descend else -np.pi/2,p.copy(),g,phase))
  time+=dur;feet=target.copy()
 edges=[1.66,2.06,2.46] if not descend else [2.46,2.06,1.66];direction=-1 if descend else 1
 for edge in edges:
  p=feet.copy();p[:,0]=edge-direction*.105;segment(p,max(.6,abs(p[0,0]-feet[0,0])/.13))
  for side in [0,1]:
   p=feet.copy();p[side,0]=edge+direction*.105;segment(p,1.5,side)
  segment(feet.copy(),.20)
 p=feet.copy();p[:,0]+=direction*.16;segment(p,1.3)
 segment(feet.copy(),.5);return points
def slope_tasks(scene):
 points=[];T=14.;start=np.array([0.,.15]);end=np.array([0.,2.25]) if scene=='hilly-terrain' else np.array([-1.55,2.95]) if scene=='urban-sidewalk' else np.array([0.,2.])
 if scene=='urban-sidewalk':start=np.array([-1.55,-.25])
 d=end-start;yaw=np.arctan2(d[0],-d[1]);right=np.array([np.cos(yaw),np.sin(yaw)])
 for t in np.arange(0,T+1/60,1/60):
  u=smooth(t/T);xy=start+d*u;p=np.array([xy-right*.112,xy+right*.112]);points.append((t,xy,yaw,p,np.array([.0008,.0008]),'slopeRoll'))
 return points
def generate(name,scene,tasks):
 seed=idle.copy();rows=[];lastw=None;spin=np.zeros(2);worst=0
 for i,(t,xy,yaw,feet,gaps,phase) in enumerate(tasks):
  h,n=surface(scene,*xy);forward=np.array([np.sin(yaw),-np.cos(yaw)]);slope=np.arctan2(-np.dot(n[:2],forward),n[2]);pitch=np.clip(slope*.45,-.22,.22)
  seed[2]=h+idle[2] if i==0 else seed[2]
  seed,error=fit_pose(seed,xy,yaw,feet,gaps,scene,pitch=pitch);w,axes,com=fk(seed);worst=max(worst,error)
  if lastw is not None:
   for s in range(2):
    if gaps[s]<.0025:
     _,normal=surface(scene,*feet[s]);tangent=np.cross(axes[s],normal);tangent/=np.linalg.norm(tangent);spin[s]+=np.dot(w[s]-lastw[s],tangent)/robot['wheels'][s]['radius']
  seed[10],seed[15]=spin;lastw=w.copy();rows.append({'t':float(t),'q':seed.tolist(),'contact':(gaps<.0025).tolist(),'gaps':gaps.tolist(),'phase':phase,'wheelTargets':feet.tolist(),'com':com.tolist(),'slopeRad':float(slope)})
  if i%180==0:print(name,i,'/',len(tasks),'residual',error,flush=True)
 times=np.array([r['t'] for r in rows]);q=np.array([r['q'] for r in rows]);curve=CubicSpline(times,q,bc_type=((1,np.zeros(16)),(1,np.zeros(16))));v=curve(times,1);a=curve(times,2)
 for i,row in enumerate(rows):row.update(v=v[i].tolist(),a=a[i].tolist(),wheelWorld=fk(np.array(row['q']))[0].ravel().tolist())
 srcpath=BASE/'inputs/stair-source-tasks.json';source=json.loads(srcpath.read_text(encoding="utf8")) if srcpath.exists() else None
 d={'schema':'robot-terrain-reference/1','id':name,'scene':scene,'jointOrder':robot['jointOrder'],'robotModelHash':robot['modelHash'],'units':'meters radians seconds','validation':'kinematic terrain reference; not torque balance','frames':rows,'v':v.tolist(),'a':a.tolist(),'source':source.get('source') if source else None,'maxTaskResidualWeighted':worst}
 (OUT/(name+'.json')).write_bytes(json.dumps(d,separators=(',',':')).encode());return d
if __name__=='__main__':
 for name in sys.argv[1:] or ['stairs-up','stairs-down','forest-slope','sidewalk-ramp']:
  if name.startswith('stairs'):generate(name,'flat-ground',stair_tasks(name.endswith('down')))
  else:generate(name,'hilly-terrain' if name=='forest-slope' else 'urban-sidewalk',slope_tasks('hilly-terrain' if name=='forest-slope' else 'urban-sidewalk'))
