import fs from 'node:fs';
import {pathToFileURL,fileURLToPath} from 'node:url';
const base=fileURLToPath(new URL('../../04-Web-Demo/dist/',import.meta.url)).replaceAll('\\','/');
const out=fileURLToPath(new URL('../inputs/',import.meta.url)).replaceAll('\\','/');
const three=pathToFileURL(base+'vendor/three.module.min.js').href;
const data=s=>'data:text/javascript;base64,'+Buffer.from(s).toString('base64');
const rewrite=p=>fs.readFileSync(base+p,'utf8').replaceAll("'three'",JSON.stringify(three));
const bvh=data(rewrite('vendor/addons/loaders/BVHLoader.js'));
const util=data(rewrite('vendor/addons/utils/BufferGeometryUtils.js'));
const gltf=data(rewrite('vendor/addons/loaders/GLTFLoader.js').replace("'../utils/BufferGeometryUtils.js'",JSON.stringify(util)));
const curve=data(rewrite('trajectory.js'));
const retarget=data(rewrite('retarget.js').replace("'three/addons/loaders/BVHLoader.js'",JSON.stringify(bvh)).replace("'./trajectory.js?v=20261207-physics3'",JSON.stringify(curve)));
const {decodeBVH,createAdapter,sliceMotion}=await import(retarget);
const {GLTFLoader}=await import(gltf),T=await import(three);
const bytes=fs.readFileSync(base+'assets/Roadrunner-IROS.glb');
const asset=await new GLTFLoader().parseAsync(bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.byteLength),'');
const root=new T.Group();root.add(asset.scene);
const profile={name:'Roadrunner shared demo model',virtualAxes:true,wheelRadius:.05,legs:['L','R'].map(side=>({
 hipYaw:{node:side+'_Hip_yaw_demo',axis:'y',min:-120,max:120},
 hipRoll:{node:side+'_Hip_roll',axis:'z',min:-12,max:12},
 hipPitch:{node:side+'_Hip_pitch',axis:'x',min:-48,max:48},
 knee:{node:side+'_Knee_pitch',axis:'x',min:-52,max:52,flexDirection:-1},
 end:side+'_Wheel_spin',wheel:{node:side+'_Wheel_spin',axis:'x'}
}))};
for(const side of ['L','R']){
 const roll=asset.scene.getObjectByName(side+'_Hip_roll'),yaw=new T.Group();
 yaw.name=side+'_Hip_yaw_demo';yaw.position.copy(roll.position);roll.parent.add(yaw);yaw.add(roll);roll.position.set(0,0,0);
 asset.scene.getObjectByName(side+'_Hip_pitch').rotation.x=0;
 asset.scene.getObjectByName(side+'_Knee_pitch').rotation.x=0;
}
const adapter=createAdapter(asset.scene,root,profile);
const catalog=JSON.parse(fs.readFileSync(base+'assets/motions/catalog.json','utf8'));
for(const entry of catalog){
 let motion=decodeBVH(fs.readFileSync(base+entry.url.slice(2),'utf8'),entry.name);
 if(entry.window)motion=sliceMotion(motion,...entry.window,entry.name);
 const reference=adapter.compile(motion,{rollingConstraint:false});
 const previous=adapter.compile(motion);
 const frames=reference.frames.map((frame,i)=>{
  const human=reference.motion.frames[i],prior=reference.motion.frames[Math.max(0,i-1)];
  const dt=Math.max(.001,human.time-prior.time);
  const kneeFlexion=human.legs.map(l=>{
   const a=new T.Vector3().fromArray(l.knee).sub(new T.Vector3().fromArray(l.hip)).normalize();
   const b=new T.Vector3().fromArray(l.foot).sub(new T.Vector3().fromArray(l.knee)).normalize();
   return Math.acos(T.MathUtils.clamp(a.dot(b),-1,1));
  });
  const yaw=new T.Euler().setFromQuaternion(new T.Quaternion().fromArray(frame.rotation),'YXZ').y;
  const q=[frame.position[0],-frame.position[2],frame.position[1],yaw,0,0];
  for(let side=0;side<2;side++)q.push(frame.steering[side],...frame.angles[side],frame.wheels[side]);
  return {time:frame.time,q,contact:frame.contact,sourceContact:frame.sourceContact,
   sourceTime:human.time/(reference.motion.timeScale||1)+(entry.window?.[0]||0),
   human:{root:human.root,orientation:human.rotation,legs:human.legs,skateDirections:human.skateDirections,
    kneeFlexion,rootVelocity:human.root.map((v,k)=>(v-prior.root[k])/dt),supportIntent:human.contact},
   robotTasks:frame.tasks};
 });
 fs.writeFileSync(out+entry.id+'.json',JSON.stringify({schema:'motion-parameters/2',id:entry.id,name:entry.name,
  source:entry,sourceFormat:'ASF+AMC -> BVH',units:{sourceLength:'meters',robotLength:'meters',angles:'radians',time:'seconds'},
  robot:profile,fps:reference.motion.fps,duration:reference.duration,timeScale:reference.motion.timeScale||1,
  sourceLegLength:motion.legLength,frames,previousFrames:previous.frames,previousMetrics:previous.metrics}));
 console.log(entry.id,frames.length,'frames, human parameters + robot joint reference');
}
