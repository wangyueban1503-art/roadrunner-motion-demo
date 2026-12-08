import {fk,inspect,projectHeight,rollingStep,clamp,norm,sub,rotate} from './geometry.mjs?v=0.3.1';
import {createTransition,sampleTransition} from './quintic.mjs';
import {ActionScheduler} from './scheduler.mjs';
import {JumpMotion} from './jump.mjs?v=0.3.1';
const JOINTS=[4,5,7,8,9,12,13,14],zero=()=>Array(16).fill(0),wrap=x=>Math.atan2(Math.sin(x),Math.cos(x));
export function sampleClip(c,time){
 const t=clamp(time,0,c.duration),j=Math.min(c.times.length-2,Math.floor(t/c.duration*(c.times.length-1))),h=c.times[j+1]-c.times[j];
 const curve=createTransition({q:c.q[j],v:c.v[j],a:c.a[j]},{q:c.q[j+1],v:c.v[j+1],a:c.a[j+1]},h),s=sampleTransition(curve,t-c.times[j]);
 const gapCurve=createTransition({q:c.gaps[j],v:c.gapV?.[j]||[0,0],a:c.gapA?.[j]||[0,0]},{q:c.gaps[j+1],v:c.gapV?.[j+1]||[0,0],a:c.gapA?.[j+1]||[0,0]},h),g=sampleTransition(gapCurve,t-c.times[j]);
 return {...s,contact:c.contact[j],gaps:g.q,gapV:g.v,gapA:g.a};
}
export class MotionMatcher{
 constructor(library){this.library=library;this.frames=[];for(const c of library.clips)if(c.id.startsWith('hdm05-')||['cc0-start','cc0-stop','cc0-low-move','cc0-weight-shift'].includes(c.id))for(let i=6;i<c.times.length-75;i+=6)if(c.contact[i].every(Boolean))this.frames.push({c,i});this.last=null;this.queries=0;}
 search(q,v,speed,turn,current,low=false,travel=[0,-1]){
  let best=null;this.queries++;
  for(const f of this.frames){const {c,i}=f;if(low!==(c.id==='cc0-low-move'))continue;let pose=0,velocity=0;for(const k of JOINTS){pose+=(q[k]-c.q[i][k])**2;velocity+=(v[k]-c.v[i][k])**2;}
   let trajectory=0;for(const horizon of [.2,.4,.7]){const j=Math.min(c.times.length-1,i+Math.round(horizon*60)),sourceTravel=(c.speed[i]+c.speed[j])*.5*horizon;trajectory+=(sourceTravel-speed*horizon)**2*18+(c.turn[j]-turn)**2*.015;}
   const lv=c.localVelocity?.[i]||[0,-c.speed[i]];trajectory+=((lv[0]-travel[0]*speed)**2+(lv[1]-travel[1]*speed)**2)*.15;
   const continuity=current?.clip===c.id&&Math.abs(current.time-c.times[i])<.24?-.035:0;
   const cost=pose+velocity*.018+trajectory+continuity;
   if(!best||cost<best.cost)best={clip:c.id,time:c.times[i],cost,poseCost:pose,velocityCost:velocity,trajectoryCost:trajectory,contacts:c.contact[i]};
  }
  this.last=best;return best;
 }
}
export class RobotController{
 constructor(robot,library,graph){this.robot=robot;this.library=library;this.graph=graph;this.clips=new Map(library.clips.map(c=>[c.id,c]));this.matcher=new MotionMatcher(library);this.reset();}
 reset(){
  const c=this.clips.get(this.library.idle.clip);this.idle={q:[...c.q[this.library.idle.index]],v:zero(),a:zero(),contact:[true,true],gaps:[.0004,.0004]};
  const low=this.clips.get(this.library.low.clip);this.low={q:[...low.q[this.library.low.index]],v:zero(),a:zero(),contact:[true,true],gaps:[.0004,.0004]};
  this.q=projectHeight(this.robot,this.idle.q,[.0004,.0004]);this.q[6]=this.q[11]=0;
  this.q=projectHeight(this.robot,this.q,[.0004,.0004]);this.v=zero();this.a=zero();this.reference=structuredClone(this.idle);this.reference.q=[...this.q];
  this.scheduler=new ActionScheduler(this.graph);this.jump=null;this.facingTarget=0;this.travelAge=0;this.active=null;this.bridge=null;this.velocity=[0,0];this.acceleration=[0,0];this.yawVelocity=0;this.yawAcceleration=0;this.intent={velocity:[0,0],turn:0,crouch:false,stance:'parallel',lockFacing:false};this.target=null;
  this.steerV=[0,0];this.steerA=[0,0];this.trackQ=[...this.q];this.trackV=zero();this.trackA=zero();this.state='idle';this.phase='idle';this.time=0;this.elapsed=0;this.searchClock=0;this.transitions=0;this.blocks=0;this.contact=[true,true];this.metrics={supportGap:0,slip:0,guard:false};this.events=[];this.paused=false;this.history=[];
 }
 setIntent(input){if(input.lockFacing!==undefined&&input.lockFacing!==this.intent.lockFacing)this.facingTarget=this.q[3];this.intent={...this.intent,...input};if(input.manual)this.target=null;}
 moveTo(x,y){if(!Number.isFinite(x)||!Number.isFinite(y))return;this.target=[clamp(x,-2.8,2.8),clamp(y,-2.8,2.8)];}
 get queue(){return this.scheduler.queue;}
 request(action){
  if(action==='jump'&&!this.jump&&this.contact.every(Boolean)&&(!this.scheduler.current||['start','stop','crouch'].includes(this.scheduler.current.name))){this.startJump();return true;}
  return this.scheduler.request(action);
 }
 startJump(){
  this.jump=new JumpMotion(this.clips,this.idle,sampleClip,this.graph.responsiveJump);this.jump.velocity=norm(this.intent.velocity)>.025?[...this.intent.velocity]:[...this.velocity];
  this.scheduler.start('jump');this.bridge=null;this.state='jump';this.phase='prepare';this.active=null;
  if(!this.intent.lockFacing&&norm(this.jump.velocity)>.025)this.facingTarget=Math.atan2(this.jump.velocity[0],-this.jump.velocity[1]);
  this.events.push({time:this.time,event:'jump-start',heightTaskM:this.jump.height,retimedSource:'HDM05 complex-jump + CC0 preparation/landing'});
 }
 preview(id){const c=this.clips.get(id);if(!c)return false;this.cancel();this.scheduler.current=null;this.graph.actions.preview=[{clip:id,phase:'preview',start:0,end:c.duration,interruptible:false}];this.beginAction('preview');return true;}
 cancel(){this.target=null;this.intent={...this.intent,velocity:[0,0],turn:0,crouch:false};this.scheduler.cancelPending();}
 transition(target,active=null){
  const from=this.reference||this.idle;let distance=0;for(const j of JOINTS)distance=Math.max(distance,Math.abs(from.q[j]-target.q[j]));
  const duration=clamp(.42+distance*.75,.45,1.15);
  const diff={q:from.q.map((x,i)=>x-target.q[i]),v:from.v.map((x,i)=>x-target.v[i]),a:from.a.map((x,i)=>x-target.a[i])};
  // Root planar and wheel spin are persistent motor state, never copied from clips.
  for(const j of [0,1,3,6,10,11,15])diff.q[j]=diff.v[j]=diff.a[j]=0;
  this.bridge={curve:createTransition(diff,{q:zero(),v:zero(),a:zero()},duration),elapsed:0,
    gaps:createTransition({q:(this.metrics.gaps||from.gaps).map((x,i)=>x-target.gaps[i]),v:[0,0],a:[0,0]},{q:[0,0],v:[0,0],a:[0,0]},duration)};
  this.active=active;this.transitions++;this.events.push({time:this.time,event:'transition',to:active?.clip||'hold'});if(this.events.length>100)this.events.shift();
 }
 chooseHold(low=false){this.transition(structuredClone(low?this.low:this.idle));this.state=low?'crouch':'idle';this.phase=low?'hold':'idle';}
 enterSegment(current){
  const seg=current.segment,clip=this.clips.get(seg.clip),target=sampleClip(clip,seg.start);
  this.transition(target,{clip:clip.id,time:seg.start,end:seg.end,kind:current.name});this.state=current.name;this.phase=seg.phase;
 }
 beginAction(name){this.enterSegment(this.scheduler.start(name));}
 advanceAction(){
  const prior=this.active,next=this.scheduler.advance();
  if(next){const seg=next.segment;if(seg.clip===prior.clip&&Math.abs(seg.start-prior.end)<.002){this.active={clip:seg.clip,time:seg.start,end:seg.end,kind:next.name};this.phase=seg.phase;}else this.enterSegment(next);}
  else {this.chooseHold(this.intent.crouch);if(norm(this.velocity)>.02&&!this.intent.crouch){this.state='locomotion';this.phase='recover';this.searchClock=1;}}
 }
 updateReference(dt,speed){
  this.searchClock+=dt;
  if(this.jump){const next=this.jump.step(dt);this.phase=next.phase;this.active={clip:next.clip,time:next.sourceTime,kind:'jump'};this.reference=next.pose;if(next.done){this.jump=null;this.scheduler.current=null;this.active=null;this.chooseHold(this.intent.crouch);}return next.pose;}
  if(!this.scheduler.current&&this.queue[0]==='jump'&&this.contact.every(Boolean)){this.scheduler.queue.shift();this.startJump();return this.updateReference(dt,speed);}
  const full=!!this.scheduler.current;
  if(!full&&!this.bridge&&this.queue.length&&speed<.24){const next=this.scheduler.dispatch(true);this.enterSegment(next);}
  else if(!full&&!this.bridge){
   if(this.intent.crouch&&speed<.012){if(this.state!=='crouch')this.chooseHold(true);}
   else if(speed<.012){if(this.state==='locomotion')this.beginAction('stop');else if(this.state!=='idle')this.chooseHold();}
   else if(this.state==='idle')this.beginAction('start');
   else if(this.state!=='locomotion'||this.searchClock>.5){
    this.searchClock=0;const local=rotate([0,0,-Math.sin(this.q[3]/2),Math.cos(this.q[3]/2)],[...this.velocity,0]);const travel=local.slice(0,2).map(x=>x/Math.max(.001,speed));
    const match=this.matcher.search(this.reference.q,this.reference.v,speed,this.yawVelocity,this.active,!!this.intent.crouch,travel);
    if(match&&(this.state!=='locomotion'||this.active?.clip!==match.clip||Math.abs((this.active?.time||0)-match.time)>.26)){
     const clip=this.clips.get(match.clip);this.transition(sampleClip(clip,match.time),{clip:clip.id,time:match.time,kind:'locomotion'});
    }this.state='locomotion';this.phase=speed<.05?'start':'glide';
   }
  }
  let target;
  if(this.active){
   const clip=this.clips.get(this.active.clip),end=this.active.end??clip.duration;this.active.time=Math.min(end,this.active.time+dt);
   target=sampleClip(clip,this.active.time);
   if(this.active.time>=end-.001&&!this.bridge){if(this.scheduler.current)this.advanceAction();else this.chooseHold(this.intent.crouch);target=this.active?sampleClip(this.clips.get(this.active.clip),this.active.time):structuredClone(this.intent.crouch?this.low:this.idle);}
  }else target=structuredClone(this.intent.crouch?this.low:this.idle);
  if(this.bridge){
   this.bridge.elapsed+=dt;const b=sampleTransition(this.bridge.curve,this.bridge.elapsed);
   for(let i=0;i<16;i++){target.q[i]+=b.q[i];target.v[i]+=b.v[i];target.a[i]+=b.a[i];}
   const correction=sampleTransition(this.bridge.gaps,this.bridge.elapsed).q;target.gaps=target.gaps.map((x,i)=>x+correction[i]);
   if(this.bridge.elapsed>=this.bridge.curve.duration)this.bridge=null;
  }
  this.reference=target;return target;
 }
 tick(dt=1/120){
  if(this.paused)return this.snapshot();dt=clamp(dt,.001,1/60);this.time+=dt;
  let desired=[...this.intent.velocity];
  if(this.target){const d=sub(this.target,this.q.slice(0,2)),r=norm(d);desired=r<.012?[0,0]:d.map(x=>x/r*Math.min(.24,Math.sqrt(2*.25*r)));if(r<.012&&norm(this.velocity)<.02)this.target=null;}
  if(this.jump&&['takeoff','flight'].includes(this.phase))desired=[...this.jump.velocity];
  const length=norm(desired);if(length>.28)desired=desired.map(x=>x*.28/length);
  // Third-order motor smoothing: bounded jerk, continuous velocity/acceleration.
  for(let i=0;i<2;i++){const a=clamp((desired[i]-this.velocity[i])*5,-.45,.45);this.acceleration[i]+=clamp(a-this.acceleration[i],-1.8*dt,1.8*dt);this.velocity[i]+=this.acceleration[i]*dt;}
  if(norm(desired)>.025){this.travelAge+=dt;if(!this.intent.lockFacing&&!this.jump)this.facingTarget=Math.atan2(desired[0],-desired[1]);}else this.travelAge=0;
  // Let the wheels establish travel before the torso catches up. Limit grounded
  // body yaw by travel speed so it does not force the inside wheel to reverse.
  const followRate=this.jump?4:Math.min(2.4,Math.max(.2,norm(this.velocity)/.16));
  let yawCommand=clamp(wrap(this.facingTarget-this.q[3])*5,-followRate,followRate);
  if(this.intent.turn){yawCommand=this.intent.turn*1.4;this.facingTarget=this.q[3];}
  if(!this.intent.lockFacing&&!this.jump&&this.travelAge<.10&&!this.intent.turn)yawCommand=0;
  const yawA=clamp((yawCommand-this.yawVelocity)*7,-8,8);this.yawAcceleration+=clamp(yawA-this.yawAcceleration,-50*dt,50*dt);this.yawVelocity+=this.yawAcceleration*dt;
  const speed=norm(this.velocity),ref=this.updateReference(dt,speed);let q=[...ref.q];q[0]=this.q[0];q[1]=this.q[1];q[3]=this.q[3]+this.yawVelocity*dt;
  // Jerk-limited third-order tracking preserves continuous position, velocity
  // and acceleration even when a finite database clip ends or a query changes.
  const h=clamp(Number(this.intent.crouch)||0,0,1),lowMode=this.active?.clip==='cc0-low-move'||this.state==='crouch';
  for(const j of [4,7,8,9,12,13,14]){
   let goal=ref.q[j];if(!this.scheduler.current)goal=lowMode?this.idle.q[j]+h*(goal-this.idle.q[j]):goal+h*(this.low.q[j]-goal);
   const w=16,jerk=clamp(w**3*(goal-this.trackQ[j])-3*w*w*this.trackV[j]-3*w*this.trackA[j],-120,120);
   const bounded=clamp(jerk,(-12-this.trackA[j])/dt,(12-this.trackA[j])/dt);
   this.trackQ[j]+=this.trackV[j]*dt+this.trackA[j]*dt*dt/2+bounded*dt**3/6;this.trackV[j]+=this.trackA[j]*dt+bounded*dt*dt/2;this.trackA[j]+=bounded*dt;q[j]=this.trackQ[j];
  }
  q[10]=this.q[10];q[15]=this.q[15];
  // Steer each hip into its own wheel velocity, including body yaw and local leg motion.
  q[6]=this.q[6];q[11]=this.q[11];const base=fk(this.robot,q),prev=fk(this.robot,this.q);
  for(let s=0;s<2;s++){
   const j=s?11:6;let localV=rotate([0,0,-Math.sin(q[3]/2),Math.cos(q[3]/2)],[...this.velocity,0]);
   const rel=sub(base.wheels[s].p,[q[0],q[1],q[2]]);localV=rotate([0,0,-Math.sin(q[3]/2),Math.cos(q[3]/2)],[this.velocity[0]-this.yawVelocity*rel[1],this.velocity[1]+this.yawVelocity*rel[0],0]);
   let steer=speed>.018?Math.atan2(localV[0],-localV[1]):this.active&&this.active.kind!=='locomotion'?ref.q[j]:this.intent.stance==='lateral'?Math.PI/2:0;
   const options=[steer-2*Math.PI,steer-Math.PI,steer,steer+Math.PI,steer+2*Math.PI].filter(x=>x>=this.robot.limits[j][0]&&x<=this.robot.limits[j][1]);
   steer=options.sort((a,b)=>Math.abs(a-this.q[j])-Math.abs(b-this.q[j]))[0]??clamp(steer,...this.robot.limits[j]);
   // Smooth hip steering acceleration; mechanical range remains explicit.
   const acc=clamp((steer-this.q[j])*20-this.steerV[s]*9,-8,8);this.steerA[s]+=clamp(acc-this.steerA[s],-35*dt,35*dt);this.steerV[s]=clamp(this.steerV[s]+this.steerA[s]*dt,-1.8,1.8);q[j]=clamp(this.q[j]+this.steerV[s]*dt,...this.robot.limits[j]);
  }
  // Low crouch is a task-space source pose; steering is solved after adaptation.
  const goals=ref.gaps.map((g,i)=>ref.contact[i]?Math.max(.0004,g):Math.max(.0004,g));
  q=projectHeight(this.robot,q,goals);
  const contact=goals.map(g=>g<.0025),raw=[...q],wanted=this.velocity.map(v=>v*dt);let step,audit,gap,legal=false,fraction=1;
  for(let attempt=0;attempt<7;attempt++){
   let candidate=raw.map((x,i)=>this.q[i]+(x-this.q[i])*fraction);candidate[0]=this.q[0];candidate[1]=this.q[1];
   const before=fk(this.robot,this.q),intermediate=goals.map((x,i)=>before.wheels[i].gap+(x-before.wheels[i].gap)*fraction);
   candidate=projectHeight(this.robot,candidate,intermediate);step=rollingStep(this.robot,this.q,candidate,wanted,contact,dt);q=step.q;
   const displacement=q.slice(0,2).map((x,i)=>x-this.q[i]);
   if(norm(displacement)>.6*dt){fraction*=.5;continue;}
   audit=inspect(this.robot,q);if(audit.floor<0){q[2]+=-audit.floor+.00015;audit=inspect(this.robot,q);}
   gap=Math.max(0,...audit.wheels.filter((w,i)=>contact[i]).map(w=>Math.abs(w.gap)));
   legal=audit.valid&&gap<.0025&&step.slip<.035&&Math.abs(q[0])<2.95&&Math.abs(q[1])<2.95;
   if(legal)break;fraction*=.5;
  }
  audit??=inspect(this.robot,q);gap??=0;
  if(legal){const v=q.map((x,i)=>(x-this.q[i])/dt);this.a=v.map((x,i)=>(x-this.v[i])/dt);this.v=v;this.q=q;this.contact=contact;}
  else {this.blocks++;this.velocity=this.velocity.map(x=>x*.85);this.v=this.v.map(x=>x*.5);this.a=this.a.map(x=>x*.5);}
  this.metrics={guard:!legal,fraction,supportGap:gap,slip:step.slip,floor:audit.floor,collision:audit.collision,gaps:legal?audit.wheels.map(w=>w.gap):this.metrics.gaps||[.0004,.0004]};
  if(this.history.length>=12000)this.history.shift();this.history.push({t:this.time,q:[...this.q],v:[...this.v],a:[...this.a],contact:[...this.contact],state:this.state,phase:this.phase,guard:!legal,slip:step.slip,collision:audit.collision,fraction});
  return this.snapshot();
 }
 snapshot(){return {q:this.q,v:this.v,a:this.a,state:this.state,phase:this.phase,contact:this.contact,queue:[...this.queue],metrics:this.metrics,match:this.matcher.last,queries:this.matcher.queries,transitions:this.transitions,blocks:this.blocks,time:this.time,target:this.target};}
}
