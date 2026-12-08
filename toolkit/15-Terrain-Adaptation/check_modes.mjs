import {gzipSync} from 'node:zlib';
import fs from 'node:fs';
import assert from 'node:assert/strict';
const root=fs.existsSync(new URL('../05-GitHub-Deploy/controller/',import.meta.url))?new URL('../05-GitHub-Deploy/controller/',import.meta.url):new URL('../../controller/',import.meta.url);
const {RobotController,sampleClip}=await import(new URL('controller.mjs',root));const {fk,inspect}=await import(new URL('geometry.mjs',root));
const load=n=>JSON.parse(fs.readFileSync(new URL(n,root))),robot=load('robot.json'),library=load('library.json'),graph=load('action-graph.json'),skills=load('skills.json');
assert.equal(skills.clips.length,5);assert.ok(skills.clips.every(c=>c.report.passed));
const cycle=skills.clips.find(c=>c.id==='alternate'),s0=sampleClip(cycle,0),s1=sampleClip(cycle,cycle.duration);let seam=0;for(const key of ['q','v','a'])s0[key].forEach((x,j)=>seam=Math.max(seam,Math.abs(x-s1[key][j])));assert.ok(seam<1e-6,'periodic C2 seam');
const specs=[['alternate',16,[[0,'alternate'],[13.2,'alternate']]],['fold-right',8,[[0,'balance'],[6,'balance']]],['swap',10,[[0,'balance'],[3.5,'swap'],[8.5,'balance']]],['ground',9,[[0,'ground'],[5,'ground']]],['ground-jump',9,[[0,'ground'],[4,'jump']]],['alternate-turn',9,[[0,'alternate'],[3,'turn'],[7,'alternate']]],['fold-turn',9,[[0,'balance'],[3,'turn'],[7,'balance']]],['combo',17,[[0,'alternate'],[3.5,'balance'],[7.5,'ground'],[12,'ground'],[14,'jump']]]];
const report={loopC2SeamError:seam,cases:{}},records=[];
for(const [name,duration,events] of specs){const c=new RobotController(robot,library,graph,skills);let index=0,episodes=[],previous='both',left=0,right=0,shellMin=1,maxLift=[0,0],holdFrames=0;
 for(let i=0;i<duration*120;i++){
  while(index<events.length&&events[index][0]<=i/120){const action=events[index++][1];if(action==='swap')c.swapSupport();else if(action==='turn')c.setIntent({velocity:[.12,0]});else c.request(action);}
  const s=c.tick(),f=fk(robot,s.q),support=s.contact[0]&&!s.contact[1]?'left':!s.contact[0]&&s.contact[1]?'right':'both';
  if(support!==previous&&support!=='both')episodes.push(support);previous=support;if(support==='left')left++;if(support==='right')right++;
  maxLift=maxLift.map((x,j)=>Math.max(x,f.wheels[j].gap));if(c.skill?.mode==='ground'&&c.phase==='rest'){shellMin=Math.min(shellMin,inspect(robot,s.q).shellGap);holdFrames++;}
 }
 const row={leftSupportFrames:left,rightSupportFrames:right,supportEpisodes:episodes,maxLiftM:maxLift,shellGapMinM:shellMin,groundHoldFrames:holdFrames,blocked:c.blocks,endedMode:c.skill?.mode||null,endPhase:c.phase};report.cases[name]=row;records.push({name,frames:c.history});console.log(name,JSON.stringify(row));
 if(name==='alternate'){assert.ok(left>90&&right>90&&episodes.length>=6,'continuous left-right support cycles');assert.equal(c.skill,null,'cycle exits safely');}
 if(name==='fold-right'){assert.ok(left>300&&maxLift[1]>.08,'sustained folded single support');assert.equal(c.skill,null);}
 if(name==='fold-right'||name==='swap')assert.ok(c.blocks<3,'fold clock must not stall on constraints');
 if(name==='swap')assert.ok(left>120&&right>120,'both support choices');
 if(name.startsWith('ground')){assert.ok(shellMin<.002,'shell actually reaches floor');assert.equal(c.skill,null,'ground rise completed');}
}
report.passed=true;fs.writeFileSync(new URL('mode-tests.json',import.meta.url),JSON.stringify(report,null,2));fs.writeFileSync(new URL('mode-records.json.gz',import.meta.url),gzipSync(JSON.stringify(records)));
