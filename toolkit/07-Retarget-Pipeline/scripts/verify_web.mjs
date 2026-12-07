import fs from 'node:fs';
import {pathToFileURL,fileURLToPath} from 'node:url';
const base=fileURLToPath(new URL('../../04-Web-Demo/dist/',import.meta.url)).replaceAll('\\','/');
const out=fileURLToPath(new URL('../outputs/',import.meta.url)).replaceAll('\\','/');
const three=pathToFileURL(base+'vendor/three.module.min.js').href;
const data=s=>'data:text/javascript;base64,'+Buffer.from(s).toString('base64');
const rewrite=p=>fs.readFileSync(base+p,'utf8').replaceAll("'three'",JSON.stringify(three));
const bvh=data(rewrite('vendor/addons/loaders/BVHLoader.js'));
const util=data(rewrite('vendor/addons/utils/BufferGeometryUtils.js'));
const gltf=data(rewrite('vendor/addons/loaders/GLTFLoader.js').replace("'../utils/BufferGeometryUtils.js'",JSON.stringify(util)));
const curve=data(rewrite('trajectory.js'));
const retarget=data(rewrite('retarget.js').replace("'three/addons/loaders/BVHLoader.js'",JSON.stringify(bvh)).replace("'./trajectory.js?v=20261207-physics3'",JSON.stringify(curve)));
const {createAdapter,decodeBVH,sliceMotion}=await import(retarget),{GLTFLoader}=await import(gltf),T=await import(three);
const {loadCheckedTrajectory,loadExperimentalTrajectory}=await import(curve);
const catalog=JSON.parse(fs.readFileSync(base+'assets/motions/catalog.json','utf8'));
globalThis.fetch=async url=>({ok:true,json:async()=>JSON.parse(fs.readFileSync(base+url.split('?')[0].replace(/^\.\//,''),'utf8'))});
const bytes=fs.readFileSync(base+'assets/Roadrunner-IROS.glb');
const asset=await new GLTFLoader().parseAsync(bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.byteLength),'');
const root=new T.Group();root.add(asset.scene);
const profile={wheelRadius:.05,legs:['L','R'].map(side=>({hipYaw:{node:side+'_Hip_yaw_demo',axis:'y',min:-120,max:120},hipRoll:{node:side+'_Hip_roll',axis:'z',min:-12,max:12},hipPitch:{node:side+'_Hip_pitch',axis:'x',min:-48,max:48},knee:{node:side+'_Knee_pitch',axis:'x',min:-52,max:52},end:side+'_Wheel_spin',wheel:{node:side+'_Wheel_spin',axis:'x'}}))};
for(const side of ['L','R']){
 const roll=asset.scene.getObjectByName(side+'_Hip_roll'),yaw=new T.Group();yaw.name=side+'_Hip_yaw_demo';yaw.position.copy(roll.position);roll.parent.add(yaw);yaw.add(roll);roll.position.set(0,0,0);
}
const adapter=createAdapter(asset.scene,root,profile),reports=[];
for(const id of ['hdm05-02','hdm05-04','hdm05-07','hdm05-01']){
 const payload=JSON.parse(fs.readFileSync(out+id+'.json','utf8'));
 if(!payload.curve)throw Error('Missing continuous trajectory curve');
 const entry=catalog.find(item=>item.id===id);
 let motion=decodeBVH(fs.readFileSync(base+entry.url.replace(/^\.\//,''),'utf8'),entry.name);
 if(entry.window)motion=sliceMotion(motion,...entry.window,entry.name);
 const compiled=await loadCheckedTrajectory(entry,motion,adapter);
 if(Math.abs(compiled.motion.frames.at(-1).time-compiled.duration)>.00001)throw Error('Source/robot timeline mismatch');
 let maximum=0;
 for(let i=0;i<payload.frames.length;i+=Math.max(1,Math.floor(payload.frames.length/40))){
  const f=payload.frames[i];adapter.apply(compiled,f.time);
  adapter.legs.forEach((leg,side)=>{maximum=Math.max(maximum,leg.end.getWorldPosition(new T.Vector3()).distanceTo(new T.Vector3().fromArray(f.feet[side])));});
 }
 if(maximum>.00001)throw Error('Web/MuJoCo geometry disagreement '+id+': '+maximum);
 const row={id,maxWheelCenterDifferenceM:maximum,continuousCurve:true};reports.push(row);console.log(JSON.stringify(row));
}
fs.writeFileSync(out+'web-mujoco-consistency.json',JSON.stringify(reports,null,2));
const experimental=[];
for(const id of ['complex-crouch','complex-single','complex-jump'])for(const physics of [false,true]){
 const entry=catalog.find(item=>item.id===id);
 let motion=decodeBVH(fs.readFileSync(base+entry.url.replace(/^\.\//,''),'utf8'),entry.name);
 const compiled=await loadExperimentalTrajectory(entry,motion,adapter,physics);
 let error=0;
 for(let i=0;i<compiled.frames.length;i+=Math.max(1,Math.floor(compiled.frames.length/30))){
  const frame=compiled.frames[i];adapter.apply(compiled,frame.time);
  adapter.legs.forEach((leg,s)=>{error=Math.max(error,leg.end.getWorldPosition(new T.Vector3()).distanceTo(new T.Vector3().fromArray(frame.feet[s])));});
 }
 if(error>.00001)throw Error('Experimental web/MuJoCo mismatch '+id+': '+error);
 const row={id,physics,maxWheelCenterDifferenceM:error};experimental.push(row);console.log(JSON.stringify(row));
}
fs.writeFileSync(out+'complex-web-mujoco-consistency.json',JSON.stringify(experimental,null,2));
