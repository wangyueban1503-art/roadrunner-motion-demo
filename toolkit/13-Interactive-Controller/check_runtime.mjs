import fs from 'node:fs';
import {performance} from 'node:perf_hooks';
const web=fs.existsSync(new URL('../05-GitHub-Deploy/controller/',import.meta.url))?new URL('../05-GitHub-Deploy/',import.meta.url):new URL('../../',import.meta.url);
const {RobotController}=await import(new URL('controller/controller.mjs',web));
const {fk,inspect,convexDistance}=await import(new URL('controller/geometry.mjs',web));
const path=new URL('controller/',web);
const robot=JSON.parse(fs.readFileSync(new URL('robot.json',path))),library=JSON.parse(fs.readFileSync(new URL('library.json',path)));
const graph=JSON.parse(fs.readFileSync(new URL('action-graph.json',path)));
let fkError=0;for(const test of robot.nativeFixtures){const f=fk(robot,test.q);f.poses.forEach((b,i)=>b.p.forEach((x,j)=>fkError=Math.max(fkError,Math.abs(x-test.positions[i][j]))));}
if(fkError>1e-7)throw Error('Native FK mismatch '+fkError);
const box=(x)=>[[x-1,-1,-1],[x+1,-1,-1],[x-1,1,-1],[x+1,1,-1],[x-1,-1,1],[x+1,-1,1],[x-1,1,1],[x+1,1,1]];
if(convexDistance(box(0),box(1))>1e-7||Math.abs(convexDistance(box(0),box(3))-1)>1e-7)throw Error('GJK box fixtures');
const cases={
 'idle':[],
 'drive-turn-stop':[{t:0,input:{velocity:[0,-.18]}},{t:2,input:{velocity:[.17,-.05],turn:.6}},{t:4,input:{velocity:[0,0],turn:0}}],
 'lateral':[{t:0,input:{velocity:[.17,0],stance:'lateral'}},{t:3,input:{velocity:[-.12,.12]}},{t:5,input:{velocity:[0,0]}}],
 'crouch-move':[{t:0,input:{velocity:[0,-.12],crouch:true}},{t:3,input:{crouch:false}},{t:5,input:{velocity:[0,0]}}],
 'jump-queue':[{t:0,action:'jump'},{t:1,action:'crouch'},{t:4,input:{velocity:[0,-.12]}}],
 'single':[{t:0,action:'single'},{t:5,input:{velocity:[.1,-.08]}}],
 'click':[{t:0,target:[.5,-.4]},{t:4,target:[-.4,-.3]}],
};
const report={fkPositionErrorM:fkError,cases:{},validation:'runtime kinematics, not physical balance'};const records=[];
for(const [name,events] of Object.entries(cases)){
 const c=new RobotController(robot,library,graph);let maxGap=0,maxSlip=0,air=0,single=0,maxSpeed=0;const begun=performance.now();let e=0;
 const duration=name==='jump-queue'?16:8;
 for(let i=0;i<duration*120;i++){
  const t=i/120;while(e<events.length&&events[e].t<=t){const ev=events[e++];if(ev.input)c.setIntent(ev.input);if(ev.action)c.request(ev.action);if(ev.target)c.moveTo(...ev.target);}
  const s=c.tick();if(!s.metrics.guard){maxGap=Math.max(maxGap,s.metrics.supportGap);maxSlip=Math.max(maxSlip,s.metrics.slip);}
  if(!s.contact.some(Boolean))air++;if(s.contact[0]!==s.contact[1])single++;maxSpeed=Math.max(maxSpeed,Math.hypot(s.v[0],s.v[1]));
 }
 const seconds=(performance.now()-begun)/1000;report.cases[name]={seconds,blocked:c.blocks,total:c.history.length,maxGap,maxSlip,air,single,maxSpeed,end:c.q.slice(0,4),transitions:c.transitions,queries:c.matcher.queries,queue:c.queue};
 records.push({name,frames:c.history});console.log(name,JSON.stringify(report.cases[name]));
}
fs.writeFileSync(new URL('runtime-records.json',import.meta.url),JSON.stringify(records));
fs.writeFileSync(new URL('runtime-report.json',import.meta.url),JSON.stringify(report,null,2));console.log('FK error',fkError);
