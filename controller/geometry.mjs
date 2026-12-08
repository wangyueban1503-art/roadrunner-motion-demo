// Native MuJoCo frame convention: metres, Z up. No dynamics or external packages.
export const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,s)=>a.map(x=>x*s);
export const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
export const norm=a=>Math.hypot(...a),clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
export function qm(a,b){const v=add(add(mul(b.slice(0,3),a[3]),mul(a.slice(0,3),b[3])),cross(a,b));return [...v,a[3]*b[3]-dot(a.slice(0,3),b.slice(0,3))];}
export function rotate(q,v){const t=mul(cross(q,v),2);return add(v,add(mul(t,q[3]),cross(q,t)));}
const aq=(axis,angle)=>[...mul(axis,Math.sin(angle/2)),Math.cos(angle/2)];
export function fk(robot,q){
 const poses=[{p:[0,0,0],r:[0,0,0,1]}];
 for(let i=1;i<robot.bodies.length;i++){
  const b=robot.bodies[i],parent=poses[b.parent];let p=add(parent.p,rotate(parent.r,b.pos)),r=qm(parent.r,b.quat);
  for(const j of b.joints){if(j.type===2)p=add(p,rotate(r,mul(j.axis,q[j.index])));else {const anchor=add(p,rotate(r,j.pos));r=qm(r,aq(j.axis,q[j.index]));p=sub(anchor,rotate(r,j.pos));}}
  poses.push({p,r});
 }
 const wheels=robot.wheels.map(w=>{const b=poses[w.body],axis=rotate(b.r,w.axis),p=add(b.p,rotate(b.r,w.center));return {p,axis,gap:p[2]-w.radius*Math.sqrt(Math.max(0,1-axis[2]**2))-w.halfWidth*Math.abs(axis[2])};});
 return {poses,wheels};
}
function linear(A,b){A=A.map((row,i)=>[...row,b[i]]);const n=b.length;for(let c=0;c<n;c++){let k=c;for(let i=c+1;i<n;i++)if(Math.abs(A[i][c])>Math.abs(A[k][c]))k=i;if(Math.abs(A[k][c])<1e-13)return null;[A[c],A[k]]=[A[k],A[c]];const d=A[c][c];for(let j=c;j<=n;j++)A[c][j]/=d;for(let i=0;i<n;i++)if(i!==c){const f=A[i][c];for(let j=c;j<=n;j++)A[i][j]-=f*A[c][j];}}return A.map(r=>r[n]);}
function closest(simplex){let best=null;
 for(let mask=1;mask<(1<<simplex.length);mask++){
  const ids=simplex.map((_,i)=>i).filter(i=>mask&(1<<i)),pts=ids.map(i=>simplex[i]);let weights;
  if(ids.length===1)weights=[1];else {const n=ids.length,A=pts.map(p=>[...pts.map(r=>dot(p,r)),1]);A.push([...Array(n).fill(1),0]);const sol=linear(A,[...Array(n).fill(0),1]);if(!sol)continue;weights=sol.slice(0,n);}
  if(weights.some(x=>x< -1e-8))continue;
  const p=pts.reduce((s,v,i)=>add(s,mul(v,weights[i])),[0,0,0]),d=dot(p,p);
  if(!best||d<best.d)best={p,d,points:pts.filter((_,i)=>weights[i]>1e-9)};
 }
 return best;
}
// GJK distance of the actual convex envelopes, not mesh visual bounding boxes.
export function convexDistance(a,b){
 const support=d=>{let av=a[0],bv=b[0],ad=-Infinity,bd=Infinity;for(const p of a){const x=dot(p,d);if(x>ad){ad=x;av=p;}}for(const p of b){const x=dot(p,d);if(x<bd){bd=x;bv=p;}}return sub(av,bv);};
 let simplex=[support([1,0,0])],c=closest(simplex);
 for(let n=0;n<40;n++){
  if(c.d<1e-14)return 0;
  const s=support(mul(c.p,-1));
  if(c.d-dot(c.p,s)<1e-11)return Math.sqrt(c.d);
  simplex=[...c.points,s];c=closest(simplex);if(!c)return 0; // Fail closed on degenerate geometry.
 }
 return 0;
}
export function inspect(robot,q,withPairs=true){
 const state=fk(robot,q);let floor=Infinity;
 const hulls=robot.hulls.map(h=>{const b=state.poses[h.body],pts=h.vertices.map(v=>add(b.p,rotate(b.r,v)));const lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];for(const p of pts)for(let k=0;k<3;k++){lo[k]=Math.min(lo[k],p[k]);hi[k]=Math.max(hi[k],p[k]);}floor=Math.min(floor,lo[2]);return {pts,lo,hi};});
 let collision=false,minimum=Infinity;
 if(withPairs)for(const [a,b] of robot.pairs){const A=hulls[a],B=hulls[b];if([0,1,2].some(k=>A.hi[k]<B.lo[k]||B.hi[k]<A.lo[k]))continue;const d=convexDistance(A.pts,B.pts);minimum=Math.min(minimum,d);if(d<1e-7){collision=true;break;}}
 let limit=0;for(let i=6;i<16;i++)limit=Math.max(limit,robot.limits[i][0]-q[i],q[i]-robot.limits[i][1]);
 return {...state,floor,shellGap:hulls[0].lo[2],collision,minEnvelopeDistance:minimum,limit,valid:!collision&&floor>=-.0002&&limit<1e-7};
}
export function projectHeight(robot,q,targetGaps,bankLimit=.28){
 q=[...q];
 // Two wheel-height tasks, two whole-body variables. Longitudinal wheel travel is free.
 for(let k=0;k<5;k++){
  const f=fk(robot,q),error=f.wheels.map((w,i)=>targetGaps[i]-w.gap);if(Math.max(...error.map(Math.abs))<1e-7)break;
  const b=[...q];b[5]+=.0001;const df=fk(robot,b).wheels.map((w,i)=>(w.gap-f.wheels[i].gap)/.0001);
  const bank=Math.abs(df[0]-df[1])>1e-6?clamp((error[0]-error[1])/(df[0]-df[1]),-.04,.04):0;
  q[5]=clamp(q[5]+bank,-bankLimit,bankLimit);q[2]+=clamp((error[0]-df[0]*bank+error[1]-df[1]*bank)/2,-.015,.015);
 }
 return q;
}
export function rollingStep(robot,previous,candidate,desired,contact,dt){
 const before=fk(robot,previous),after=fk(robot,candidate);let A00=1,A01=0,A11=1,b0=desired[0],b1=desired[1];
 for(let i=0;i<2;i++)if(contact[i]){
  const ax=after.wheels[i].axis,off=sub(after.wheels[i].p,before.wheels[i].p),w=100;
  A00+=w*ax[0]**2;A01+=w*ax[0]*ax[1];A11+=w*ax[1]**2;const e=dot(off,ax);b0-=w*ax[0]*e;b1-=w*ax[1]*e;
 }
 const det=A00*A11-A01*A01,dx=(b0*A11-b1*A01)/det,dy=(b1*A00-b0*A01)/det;
 candidate[0]+=dx;candidate[1]+=dy;
 const final=fk(robot,candidate);let slip=0;
 for(let i=0;i<2;i++){
  const ax=final.wheels[i].axis,delta=sub(final.wheels[i].p,before.wheels[i].p),tangent=cross(ax,[0,0,1]),n=norm(tangent);
  if(contact[i]){slip=Math.max(slip,Math.abs(dot(delta,ax))/dt);candidate[i?15:10]=previous[i?15:10]+dot(delta,tangent)/Math.max(1e-8,n)/robot.wheels[i].radius;}
  else candidate[i?15:10]=previous[i?15:10];
 }
 return {q:candidate,slip};
}
