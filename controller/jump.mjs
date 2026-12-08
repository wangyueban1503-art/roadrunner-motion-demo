// Retimed source tasks for a responsive kinematic jump, not a physical jump controller.
const smooth=u=>{u=Math.max(0,Math.min(1,u));return u*u*u*(10-15*u+6*u*u);};
export const JUMP_TIMING={prepare:.05,takeoff:.04,flight:.72,landing:.14,recover:.14};
export class JumpMotion{
 constructor(clips,idle,sample,options={}){this.sample=sample;this.idle=idle;this.prep=clips.get('cc0-prepare');this.source=clips.get('complex-jump');this.land=clips.get('cc0-land');this.elapsed=0;this.height=options.wheelClearanceTargetM||.14;this.timing={...JUMP_TIMING,...options.phaseSeconds,flight:.72};
  this.begin=this.source.markers.flight;this.end=this.source.markers.landing;this.takeoff=this.source.markers.takeoff;this.first=sample(this.source,this.begin).gaps;this.last=sample(this.source,this.end).gaps;
  this.peak=0;for(let i=0;i<=100;i++)this.peak=Math.max(this.peak,this.raw(i/100));
 }
 raw(u){const g=this.sample(this.source,this.begin+(this.end-this.begin)*u).gaps;return Math.max(0,(g[0]+g[1]-(this.first[0]+this.first[1])*(1-u)-(this.last[0]+this.last[1])*u)/2);}
 step(dt){this.elapsed+=dt;let t=this.elapsed,c,start,end,phase='prepare',u;
  for(const [name,duration] of Object.entries(this.timing)){phase=name;if(t<=duration){u=smooth(t/duration);break;}t-=duration;u=1;}
  if(phase==='prepare'){c=this.prep;start=0;end=c.duration;}
  else if(phase==='takeoff'){c=this.source;start=this.takeoff;end=this.begin;}
  else if(phase==='flight'){c=this.source;start=this.begin;end=this.end;}
  else if(phase==='landing'){c=this.land;start=0;end=c.duration;}
  else {c=this.land;start=end=c.duration;}
  const sourceTime=start+(end-start)*u,pose=this.sample(c,sourceTime);pose.gaps=[.0004,.0004];pose.contact=[true,true];
  if(phase==='flight'){let lift=this.height*this.raw(u)/Math.max(1e-8,this.peak);if(this.obstaclePlan){if(!this.clearanceHold&&this.clearanceRelease===undefined)this.clearanceRelease=t;const floor=.09*smooth(t/.20)*(this.clearanceRelease===undefined?1:1-smooth((t-this.clearanceRelease)/.20));lift=.5*(lift+floor+Math.sqrt((lift-floor)**2+1e-8));}pose.gaps=[.0004+lift,.0004+lift];pose.contact=pose.gaps.map(g=>g<.0025);}
  if(phase==='recover')pose.q=pose.q.map((x,i)=>x+(this.idle.q[i]-x)*u);
  // The final controller's jerk-limited tracker handles the changed source clock.
  pose.v=Array(16).fill(0);pose.a=Array(16).fill(0);
  return {pose,phase,clip:c.id,sourceTime,done:this.elapsed>=Object.values(this.timing).reduce((a,b)=>a+b,0)};
 }
}
