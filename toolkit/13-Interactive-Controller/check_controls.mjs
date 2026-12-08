import fs from 'node:fs';
import assert from 'node:assert/strict';
const root=fs.existsSync(new URL('../05-GitHub-Deploy/controller/',import.meta.url))?new URL('../05-GitHub-Deploy/controller/',import.meta.url):new URL('../../controller/',import.meta.url);
const {RobotController}=await import(new URL('controller.mjs',root)),{fk}=await import(new URL('geometry.mjs',root));
const robot=JSON.parse(fs.readFileSync(new URL('robot.json',root))),library=JSON.parse(fs.readFileSync(new URL('library.json',root))),graph=JSON.parse(fs.readFileSync(new URL('action-graph.json',root))),wrap=x=>Math.atan2(Math.sin(x),Math.cos(x));
const report={cases:[]},records=[];
for(const [name,velocity,locked,jump] of [['follow-right',[.16,0],false,false],['follow-reverse',[0,.16],false,false],['locked-reverse',[0,.16],true,false],['jump-idle',[0,0],false,true],['jump-moving',[.16,0],false,true],['jump-top-speed',[0,-.28],false,true],['jump-locked',[.16,0],true,true]]){
 const c=new RobotController(robot,library,structuredClone(graph));c.setIntent({velocity,lockFacing:locked});
 if(jump&&name!=='jump-idle')for(let i=0;i<240;i++)c.tick();
 const origin=c.time,initialYaw=c.q[3];if(jump)assert.ok(c.request('jump'));
 let firstAir=null,maxHeight=0,firstJumpState=c.state,completed=null;
 for(let i=0;i<480;i++){const s=c.tick();const f=fk(robot,s.q);maxHeight=Math.max(maxHeight,Math.min(...f.wheels.map(w=>w.gap)));if(!s.contact.some(Boolean)&&firstAir===null)firstAir=c.time-origin;if(jump&&!c.jump&&completed===null)completed=c.time-origin;}
 const expected=Math.atan2(velocity[0],-velocity[1]),error=locked?Math.abs(wrap(c.q[3]-initialYaw)):Math.hypot(...velocity)>.01?Math.abs(wrap(c.q[3]-expected)):0;
 const early=c.history.find(f=>Math.hypot(f.q[0],f.q[1])>.005&&Math.abs(wrap(expected-f.q[3]))>.35);
 const row={name,headingErrorRad:error,firstJumpState,firstAirSeconds:firstAir,maxWheelClearanceM:maxHeight,completedSeconds:completed,blocked:c.blocks,movedBeforeBodyAligned:!!early};report.cases.push(row);records.push({name,frames:c.history});console.log(row);
 if(name.startsWith('follow-'))assert.ok(early,name+' must move before body alignment');
 assert.ok(error<.13,name+' body follow/lock');if(jump){assert.equal(firstJumpState,'jump');assert.ok(firstAir<.30,name+' latency');assert.ok(maxHeight>.12,name+' height');assert.ok(completed<1.05,name+' duration');}
}
report.passed=true;fs.writeFileSync(new URL('controls-tests.json',import.meta.url),JSON.stringify(report,null,2));const path=new URL('runtime-records.json',import.meta.url),existing=JSON.parse(fs.readFileSync(path));fs.writeFileSync(path,JSON.stringify([...existing.filter(x=>!records.some(r=>r.name===x.name)),...records]));
