import {createTransition,sampleTransition} from './quintic.mjs';
export class SkillMotion{
 constructor(mode,side,clips,idle,sample){this.mode=mode;this.side=side;this.clips=clips;this.idle=idle;this.sample=sample;this.age=0;this.clock=0;this.exiting=false;this.exitCurve=null;this.cycles=0;this.phase='enter';
  this.clip=clips.get(mode==='alternate'?'alternate':mode==='balance'?(side==='left'?'fold-left':'fold-right'):'ground-down');
 }
 requestExit(){this.exiting=true;}
 step(dt){
  this.age+=dt;let pose,done=false;
  if(this.mode==='alternate'){
   if(this.exitCurve){this.exitCurve.time+=dt;pose=sampleTransition(this.exitCurve.q,this.exitCurve.time);pose.gaps=sampleTransition(this.exitCurve.g,this.exitCurve.time).q;pose.contact=[true,true];this.phase='recover';done=this.exitCurve.time>=.6;}
   else {this.clock+=dt;this.cycles=Math.floor(this.clock/this.clip.duration);pose=this.sample(this.clip,this.clock%this.clip.duration);
    if(this.age<1.6){const T=1.6,u=this.age/T,w=u**3*(10-15*u+6*u*u),dw=30*u*u*(1-u)**2/T,ddw=60*u*(1-u)*(1-2*u)/(T*T);const sourceQ=[...pose.q],sourceV=[...pose.v];pose.q=pose.q.map((v,j)=>this.idle.q[j]+w*(v-this.idle.q[j]));pose.v=pose.v.map((v,j)=>w*v+dw*(sourceQ[j]-this.idle.q[j]));pose.a=pose.a.map((v,j)=>w*v+2*dw*sourceV[j]+ddw*(sourceQ[j]-this.idle.q[j]));pose.gaps=pose.gaps.map(g=>.0004+w*(g-.0004));pose.contact=pose.gaps.map(g=>g<.0025);}
    this.phase=pose.contact[0]&&!pose.contact[1]?'leftSupport':!pose.contact[0]&&pose.contact[1]?'rightSupport':'transfer';
    if(this.exiting&&pose.gaps.every(g=>g<.0026))this.exitCurve={time:0,q:createTransition(pose,{q:this.idle.q,v:Array(16).fill(0),a:Array(16).fill(0)},.6),g:createTransition({q:pose.gaps,v:[0,0],a:[0,0]},{q:[.0004,.0004],v:[0,0],a:[0,0]},.6)};
   }
  }else if(this.mode==='balance'){
   this.clock=Math.max(0,Math.min(this.clip.duration,this.clock+(this.exiting?-dt:dt)));pose=this.sample(this.clip,this.clock);this.phase=this.exiting?'recover':this.clock>=this.clip.duration?'hold':'enter';done=this.exiting&&this.clock<=0;
  }else {
   if(this.exiting&&this.phase!=='rise'){
    if(this.clock>=this.clip.duration-.001){this.clip=this.clips.get('ground-up');this.clock=0;this.phase='rise';}
    else this.phase='abort';
   }
   if(this.phase==='abort'){this.clock=Math.max(0,this.clock-dt);pose=this.sample(this.clip,this.clock);done=this.clock<=0;}
   else {this.clock=Math.min(this.clip.duration,this.clock+dt);pose=this.sample(this.clip,this.clock);if(this.phase==='rise')done=this.clock>=this.clip.duration;else this.phase=this.clock>=this.clip.duration?'rest':'lower';}
  }
  return {pose,phase:this.phase,clip:this.clip.id,clipTime:this.mode==='alternate'?this.clock%this.clip.duration:this.clock,done,cycles:this.cycles};
 }
}
