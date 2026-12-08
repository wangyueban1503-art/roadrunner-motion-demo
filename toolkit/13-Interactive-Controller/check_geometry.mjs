import fs from 'node:fs';
import assert from 'node:assert/strict';
const root=fs.existsSync(new URL('../05-GitHub-Deploy/controller/',import.meta.url))?new URL('../05-GitHub-Deploy/controller/',import.meta.url):new URL('../../controller/',import.meta.url);
const {inspect}=await import(new URL('geometry.mjs',root));
const {createTransition,sampleTransition}=await import(new URL('quintic.mjs',root));
const r=JSON.parse(fs.readFileSync(new URL('robot.json',root)));let colliding=0;
for(const f of r.nativeGeometryFixtures){assert.equal(inspect(r,f.q).collision,f.collision,'Native GJK mismatch at '+f.nativeClearance);colliding+=f.collision?1:0;}
let error=0;for(let i=0;i<20;i++){
 const from={q:[Math.sin(i),Math.cos(i)],v:[.2*i,-.1*i],a:[.3,-.2]},to={q:[Math.cos(i),Math.sin(i)],v:[-.2,.1],a:[-.1,.2]},c=createTransition(from,to,.65);
 for(const [time,expected] of [[0,from],[.65,to]]){const s=sampleTransition(c,time);for(const field of ['q','v','a'])for(let j=0;j<2;j++)error=Math.max(error,Math.abs(s[field][j]-expected[field][j]));}
}assert.ok(error<1e-9);const report={nativeCollisionFixtures:r.nativeGeometryFixtures.length,collidingFixtures:colliding,C2BoundaryMaxError:error,passed:true};fs.writeFileSync(new URL('geometry-tests.json',import.meta.url),JSON.stringify(report,null,2));console.log(report);
