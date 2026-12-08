import fs from 'node:fs';
import {pathToFileURL,fileURLToPath} from 'node:url';
import assert from 'node:assert/strict';
import zlib from 'node:zlib';
const web=fileURLToPath(fs.existsSync(new URL('../05-GitHub-Deploy/',import.meta.url))?new URL('../05-GitHub-Deploy/',import.meta.url):new URL('../../',import.meta.url)),three=pathToFileURL(web+'vendor/three.module.min.js').href,data=s=>'data:text/javascript;base64,'+Buffer.from(s).toString('base64'),rewrite=p=>fs.readFileSync(web+p,'utf8').replaceAll("'three'",JSON.stringify(three));
const {fk}=await import(pathToFileURL(web+'controller/geometry.mjs'));
const util=data(rewrite('vendor/addons/utils/BufferGeometryUtils.js')),gltf=data(rewrite('vendor/addons/loaders/GLTFLoader.js').replace("'../utils/BufferGeometryUtils.js'",JSON.stringify(util))),{GLTFLoader}=await import(gltf),{createPoseAdapter}=await import(data(rewrite('controller/pose-adapter.mjs'))),T=await import(three);
const bytes=fs.readFileSync(web+'assets/Roadrunner-IROS.glb'),asset=await new GLTFLoader().parseAsync(bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.byteLength),''),adapter=createPoseAdapter(asset.scene),robot=JSON.parse(fs.readFileSync(web+'controller/robot.json'));
const evidence=process.argv[2]?pathToFileURL(process.argv[2].replaceAll('\\','/')+'/'):new URL('.',import.meta.url);
const recordPath=new URL('runtime-records.json',evidence);const records=JSON.parse(fs.existsSync(recordPath)?fs.readFileSync(recordPath):zlib.gunzipSync(fs.readFileSync(new URL('runtime-records.json.gz',evidence))));let error=0,count=0;
for(const record of records)for(let i=0;i<record.frames.length;i+=17){const q=record.frames[i].q;adapter.apply(q);const native=fk(robot,q);for(let side=0;side<2;side++){const p=adapter.wheelNodes[side].getWorldPosition(new T.Vector3()),w=native.wheels[side].p;error=Math.max(error,p.distanceTo(new T.Vector3(w[0],w[2],-w[1])));}count++;}
assert.ok(error<1e-5,'Web/native wheel mismatch '+error);const report={poses:count,wheelCenterDifferenceMaxM:error,passed:true};fs.writeFileSync(new URL('visual-tests.json',evidence),JSON.stringify(report,null,2));console.log(report);
