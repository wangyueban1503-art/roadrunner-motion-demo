"""HDM05 forward/lift tasks -> symmetric periodic wheel strides, not bone angles."""
from fit_terrain import *
from scipy.ndimage import gaussian_filter1d
srcpath=LAB/'14-Skating-Actions/inputs/skating-cycle-120hz.json';source=json.loads(srcpath.read_text(encoding='utf8'));fs=source['frames'];st=np.array([f['time'] for f in fs]);root=np.array([f['root'] for f in fs]);direction=np.gradient(root,st,axis=0);direction[:,1]=0;direction/=np.maximum(.001,np.linalg.norm(direction,axis=1))[:,None]
forward=np.array([[np.dot(np.array(f['legs'][s]['foot'])-f['legs'][s]['hip'],direction[i]) for s in [0,1]] for i,f in enumerate(fs)]);signal=(forward[:,0]-forward[:,1])/2;phase=st/st[-1]*2*np.pi;A=np.column_stack([np.cos(phase),np.sin(phase),np.cos(2*phase),np.sin(2*phase)]);coef=np.linalg.lstsq(A,signal,rcond=None)[0]
LO[[4,5,7,8]]=[-.74,-.76,-.74,-.76];HI[[4,5,7,8]]=[.74,.76,.74,.76]
T=4.2;times=np.linspace(0,T,169);p=times/T*2*np.pi;design=np.column_stack([np.cos(p),np.sin(p),np.cos(2*p),np.sin(2*p)]);d=design@coef;d-=(d.max()+d.min())/2;d=d/max(abs(d))*.075
old=json.loads((WEB/'controller/skills.json').read_text(encoding='utf8'));baseline=next(c for c in old['clips'] if c['id']=='alternate');lifts=np.array(baseline['gaps']);lifts=(lifts-lifts.min(axis=0))/np.maximum(.001,np.ptp(lifts,axis=0));gaps=.0015+.045*lifts;seed=idle.copy();q=[];errors=[]
for i,t in enumerate(times):
 feet=np.array([[-.112,-d[i]],[.112,d[i]]]);seed,error=fit_pose(seed,[0,0],0,feet,gaps[i],'flat-ground');q.append(seed.copy());errors.append(error)
q=np.array(q);q[-1]=q[0];curve=CubicSpline(times,q,bc_type='periodic');q=curve(times);v=curve(times,1);a=curve(times,2);gaps[-1]=gaps[0];gc=CubicSpline(times,gaps,bc_type='periodic')
data={**baseline,'duration':T,'times':times.tolist(),'name':'大步幅左右交替滑行','q':q.tolist(),'v':v.tolist(),'a':a.tolist(),'gaps':gaps.tolist(),'gapV':gc(times,1).tolist(),'gapA':gc(times,2).tolist(),'contact':(gaps<.0025).tolist(),'source':{**baseline['source'],'sha256':hashlib.sha256(srcpath.read_bytes()).hexdigest(),'adaptation':'Measured foot-minus-hip projection along root velocity -> periodic Fourier task (two harmonics), symmetric ±75mm fore/aft targets + measured support/lift timing -> robot IK. No human joint angle copy.'},'foreAftTaskM':np.column_stack([d,-d]).tolist(),'report':{'passed':False,'pending':'final runtime and native audit','maxTaskResidualWeighted':max(errors),'foreAftPeakToPeakM':float(np.ptp(d))}}
data.pop('curve',None);(OUT/'alternate-stride.json').write_bytes(json.dumps(data,separators=(',',':')).encode());print(data['report'],flush=True)
