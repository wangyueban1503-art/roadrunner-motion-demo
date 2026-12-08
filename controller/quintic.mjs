// Boundary-matching prototype only. Geometry/contact correction is still required.
export function createTransition(from,to,duration){
  if(!(duration>0))throw Error('duration must be positive');
  const n=from.q.length;
  if([from.v,from.a,to.q,to.v,to.a].some(a=>a.length!==n))throw Error('channel count mismatch');
  const coefficients=Array.from({length:n},(_,j)=>{
    const c0=from.q[j],c1=from.v[j]*duration,c2=from.a[j]*duration**2/2;
    const p=to.q[j]-c0-c1-c2,v=to.v[j]*duration-c1-2*c2,a=to.a[j]*duration**2-2*c2;
    return [c0,c1,c2,10*p-4*v+a/2,-15*p+7*v-a,6*p-3*v+a/2];
  });
  return {duration,coefficients,validation:'C2-boundaries-only-not-contact-validated'};
}
export function sampleTransition(curve,time){
  const u=Math.max(0,Math.min(1,time/curve.duration));
  const q=[],v=[],a=[];
  for(const c of curve.coefficients){
    q.push(c.reduce((sum,value,k)=>sum+value*u**k,0));
    v.push(c.reduce((sum,value,k)=>sum+(k?k*value*u**(k-1)/curve.duration:0),0));
    a.push(c.reduce((sum,value,k)=>sum+(k>1?k*(k-1)*value*u**(k-2)/curve.duration**2:0),0));
  }
  return {q,v,a};
}
export function inspectBounds(curve,limits,sampleRate=120){
  let maximum=0,maximumSpeed=0;
  const count=Math.ceil(curve.duration*sampleRate);
  for(let i=0;i<=count;i++){
    const pose=sampleTransition(curve,curve.duration*i/count);
    pose.q.forEach((value,j)=>{maximum=Math.max(maximum,limits[j][0]-value,value-limits[j][1],0);maximumSpeed=Math.max(maximumSpeed,Math.abs(pose.v[j]));});
  }
  return {maxLimitExcess:maximum,maxSpeed:maximumSpeed,geometryValidated:false};
}
