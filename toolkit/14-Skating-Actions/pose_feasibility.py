"""Search geometry-feasible folded support and ground-rest poses within existing joint limits."""
from pathlib import Path
import json,sys,numpy as np,mujoco
from scipy.optimize import least_squares
BASE=Path(__file__).resolve().parent;LAB=BASE.parent
M=mujoco.MjModel.from_xml_path(str(LAB/'07-Retarget-Pipeline/model/Roadrunner-Shared.xml'));D=mujoco.MjData(M)
P=json.loads((LAB/'07-Retarget-Pipeline/model/robot-profile.json').read_text());G=M.geom('ground').id;H=[M.geom(f'hull_{i:02d}').id for i in range(9)];W=[M.geom(s+'_tire_contact').id for s in ['L','R']];WB=[M.body(s+'_05_Wheel').id for s in ['L','R']];PAIRS=[(H[a],H[b]) for a,b in P['collisionPairs']]
def fk(q):
 D.qpos[:]=q;mujoco.mj_kinematics(M,D);mujoco.mj_comPos(M,D)
 floor=np.array([mujoco.mj_geomDistance(M,D,G,h,.5,None) for h in H]);gaps=np.array([mujoco.mj_geomDistance(M,D,G,w,.5,None) for w in W]);clear=np.array([mujoco.mj_geomDistance(M,D,a,b,.03,None) for a,b in PAIRS]);return floor,gaps,clear,D.xpos[WB].copy(),D.subtree_com[1].copy()
def search(kind):
 active=[0,1,2,4,5,7,8,9,12,13,14];lo=np.array([-.2,-.2,-.2,-1.55,-.5,-.209,-.838,-.907,-.209,-.838,-.907]);hi=np.array([.2,.2,.3,1.55,.5,.209,.838,0,.209,.838,0]);best=None
 if kind=='single':
  lo[4]=-.6;hi[4]=.6;lo[7]=-.55;hi[7]=-.12;lo[9]=.48;lo[10]=-.907;hi[10]=-.78
 for i in range(8):
  x=np.zeros(11);x[2]=-.015;x[6]=x[9]=.3;x[7]=x[10]=-.6
  if kind=='ground':x[3]=(-1 if i%2 else 1)*(.5+i*.08)
  else:x[3]=.1;x[4]=(.1 if i%2 else -.1);x[7]=-.85;x[10]=-.3
  def residual(x):
   q=np.zeros(16);q[active]=x;f,g,c,w,com=fk(q)
   if kind=='ground':tasks=np.r_[f[0]*1200,np.maximum(0,g-.005)*60,(q[[9,14]]+.86)*.3]
   else:tasks=np.r_[(g[0]-.0018)*2000,(g[1]-.10)*1000,(com[:2]-w[0,:2])*30,(q[14]+.89)*.8,(q[13]-.65)*.4]
   return np.r_[tasks,np.maximum(0,.0001-f)*3000,np.maximum(0,.0005-c)*2000,x[:2]*.05,x[4]*.05]
  opt=least_squares(residual,np.clip(x,lo+1e-6,hi-1e-6),bounds=(lo,hi),max_nfev=70,ftol=1e-7,xtol=1e-7,gtol=1e-7)
  q=np.zeros(16);q[active]=opt.x;f,g,c,w,com=fk(q);valid=f.min()>-.0002 and c.min()>-.0002
  score=(abs(f[0]) if kind=='ground' else abs(g[0]-.0018)+abs(g[1]-.10))+(0 if valid else 1)
  if best is None or score<best['score']:best={'kind':kind,'score':float(score),'q':q.tolist(),'floor':f.tolist(),'gaps':g.tolist(),'clearance':float(c.min()),'wheels':w.tolist(),'com':com.tolist(),'geometryValid':bool(valid)}
 (BASE/'outputs'/(kind+'-pose.json')).write_text(json.dumps(best,indent=2));print(json.dumps(best),flush=True)
if __name__=='__main__':
 for kind in sys.argv[1:] or ['single','ground']:search(kind)
