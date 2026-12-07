"""Local MuJoCo-native equilibrium and LQR; all actuation is at motor joints."""
import numpy as np
import mujoco
from scipy.optimize import least_squares
from scipy.linalg import solve_discrete_are

class LocalLQR:
    def __init__(self,m):
        self.m=m;self.d=mujoco.MjData(m);self.previous=None
        self.columns=np.array([m.jnt_qposadr[m.actuator_trnid[a,0]] for a in range(m.nu)])
        self.limits=m.actuator_ctrlrange[:,1].copy()
        self.failures=0;self.updates=0;self.last_equilibrium_error=None
    def update(self,target):
        m,d=self.m,self.d
        q=target.copy();q[2]-=.0008
        q[10]=q[15]=0
        def residual(x):
            d.qpos[:]=q;d.qpos[[2,4,5]]=x;d.qvel[:]=0;d.qacc[:]=0
            mujoco.mj_inverse(m,d)
            return np.r_[d.qfrc_inverse[:6]*np.array([1,1,1,10,10,10]),(x-q[[2,4,5]])*.0001]
        low=np.array([q[2]-.025,q[4]-.2,q[5]-.2])
        high=np.array([q[2]+.025,q[4]+.2,q[5]+.2])
        start=q[[2,4,5]]
        opt=least_squares(residual,np.clip(start,low+1e-8,high-1e-8),bounds=(low,high),max_nfev=80,ftol=1e-7,xtol=1e-7,gtol=1e-7)
        residual(opt.x);eq=d.qpos.copy();eq[10]=target[10];eq[15]=target[15]
        tau=d.qfrc_inverse[self.columns].copy();self.previous=tau
        d.ctrl[:]=tau;mujoco.mj_forward(m,d)
        self.last_equilibrium_error=float(np.linalg.norm(d.qacc))
        A=np.zeros((2*m.nv,2*m.nv));B=np.zeros((2*m.nv,m.nu))
        mujoco.mjd_transitionFD(m,d,1e-6,1,A,B,None,None)
        qcost=np.array([1,1,1500,80,3000,3000,25,80,120,120,.0001,25,80,120,120,.0001])
        Q=np.diag(np.r_[qcost,np.r_[2,2,20,10,30,30,np.full(10,2)]])
        R=np.diag(.1/np.maximum(self.limits,.1)**2)
        try:
            P=solve_discrete_are(A,B,Q,R)
            K=np.linalg.solve(R+B.T@P@B,B.T@P@A)
            if not np.isfinite(K).all():raise ValueError('Nonfinite gain')
            if np.max(np.abs(K))>2000:raise ValueError('Ill-conditioned local feedback gain')
            self.K=K;self.eq=eq;self.tau=tau;self.updates+=1
        except Exception:
            self.failures+=1
            if not hasattr(self,'K'):raise
        return self.eq
    def control(self,q,qv,target,targetv):
        desired=target.copy();desired[[2,4,5]]=self.eq[[2,4,5]]
        error=np.r_[q-desired,qv-targetv]
        return np.clip(self.tau-self.K@error,-self.limits,self.limits)
