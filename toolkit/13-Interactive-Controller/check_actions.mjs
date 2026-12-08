import fs from 'node:fs';
import assert from 'node:assert/strict';
const root=fs.existsSync(new URL('../05-GitHub-Deploy/controller/',import.meta.url))?new URL('../05-GitHub-Deploy/controller/',import.meta.url):new URL('../../controller/',import.meta.url);
const {ActionScheduler}=await import(new URL('scheduler.mjs',root));
const graph=JSON.parse(fs.readFileSync(new URL('action-graph.json',root))),library=JSON.parse(fs.readFileSync(new URL('library.json',root)));
assert.equal(library.clips.filter(c=>c.id.startsWith('cc0-')).length,8);
for(const phases of Object.values(graph.actions))for(const s of phases){const c=library.clips.find(c=>c.id===s.clip);assert.ok(c);assert.ok(s.end>s.start&&s.start>=0&&s.end<=c.duration+.001);}
const s=new ActionScheduler(graph);assert.ok(s.request('jump'));assert.equal(s.dispatch(false),null);assert.equal(s.dispatch(true).segment.phase,'prepare');s.request('single');
const seen=['prepare'];while(s.current){s.advance();if(s.current)seen.push(s.current.segment.phase);assert.equal(s.dispatch(false),null);}
assert.deepEqual(seen,['prepare','takeoff','flight','landing','recover']);assert.equal(s.dispatch(true).name,'single');assert.equal(s.request('crawl'),false);
const report={stage:1,sourceClipsAdded:7,robotClipsAdded:8,totalRobotClips:library.clips.length,jumpPhases:seen,queueLocksVerified:true,allGraphSegmentsResolved:true,scope:'source extraction, robot-specific fitting and phase graph; no dynamic balance claim'};
fs.writeFileSync(new URL('stage1-report.json',import.meta.url),JSON.stringify(report,null,2));console.log(JSON.stringify(report));
