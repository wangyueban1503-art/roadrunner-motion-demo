/** Source-task extraction only. Human joint angles are NOT robot motor angles. */
import fs from 'node:fs';
import crypto from 'node:crypto';
import {fileURLToPath,pathToFileURL} from 'node:url';
const here=fileURLToPath(new URL('.',import.meta.url)),lab=fileURLToPath(new URL('../',import.meta.url));
const web=fs.existsSync(lab+'05-GitHub-Deploy/')?lab+'05-GitHub-Deploy/':fileURLToPath(new URL('../../',import.meta.url)),out=here+'inputs/';fs.mkdirSync(out,{recursive:true});
const source=process.argv[2]||lab+'12-Interactive-Motion-Plan/data/Quaternius-AnimationLibrary.glb';
const bytes=fs.readFileSync(source),hash=crypto.createHash('sha256').update(bytes).digest('hex');
const jsonLength=bytes.readUInt32LE(12),doc=JSON.parse(bytes.subarray(20,20+jsonLength));
const binOffset=20+jsonLength,binLength=bytes.readUInt32LE(binOffset),bin=bytes.subarray(binOffset+8,binOffset+8+binLength);
// Retain animation accessors and original hierarchy, discard render/skin resources.
// This avoids loading textures, canvases or GPU resources in the CPU-only extractor.
for(const n of doc.nodes){delete n.mesh;delete n.skin;}
for(const key of ['meshes','skins','materials','textures','images','samplers'])delete doc[key];
let encoded=Buffer.from(JSON.stringify(doc));encoded=Buffer.concat([encoded,Buffer.alloc((4-encoded.length%4)%4,32)]);
const rebuilt=Buffer.alloc(12+8+encoded.length+8+bin.length);rebuilt.writeUInt32LE(0x46546c67,0);rebuilt.writeUInt32LE(2,4);rebuilt.writeUInt32LE(rebuilt.length,8);
rebuilt.writeUInt32LE(encoded.length,12);rebuilt.writeUInt32LE(0x4e4f534a,16);encoded.copy(rebuilt,20);
rebuilt.writeUInt32LE(bin.length,20+encoded.length);rebuilt.writeUInt32LE(0x004e4942,24+encoded.length);bin.copy(rebuilt,28+encoded.length);
const three=pathToFileURL(web+'vendor/three.module.min.js').href,data=s=>'data:text/javascript;base64,'+Buffer.from(s).toString('base64');
const rewrite=p=>fs.readFileSync(web+p,'utf8').replaceAll("'three'",JSON.stringify(three));
const util=data(rewrite('vendor/addons/utils/BufferGeometryUtils.js'));
const gltf=data(rewrite('vendor/addons/loaders/GLTFLoader.js').replace("'../utils/BufferGeometryUtils.js'",JSON.stringify(util)));
const T=await import(three),{GLTFLoader}=await import(gltf);
const asset=await new GLTFLoader().parseAsync(rebuilt.buffer.slice(rebuilt.byteOffset,rebuilt.byteOffset+rebuilt.byteLength),'');
const requests=[
 ['idle','Idle_Loop','待机微调'],['low-move','Crouch_Fwd_Loop','低姿态移动'],['low-hold','Crouch_Idle_Loop','低姿态保持'],
 ['jump-prepare','Jump_Start','起跳准备'],['landing','Jump_Land','落地缓冲'],['slow-shift','Walk_Loop','慢速重心转换参考'],['accelerate','Jog_Fwd_Loop','加速节奏参考'],
];
const round=(x,n=9)=>Number(x.toFixed(n)),point=node=>node.getWorldPosition(new T.Vector3()).toArray(),vec=p=>new T.Vector3().fromArray(p);
const quantile=(values,p)=>[...values].sort((a,b)=>a-b)[Math.floor((values.length-1)*p)];
const provenance={creator:'Quaternius',pack:'Universal Animation Library (free subset)',license:'CC0-1.0',
 officialUrl:'https://quaternius.com/packs/universalanimationlibrary.html',
 downloadedUrl:'https://raw.githubusercontent.com/pmndrs/ecctrl/e2cab804f9f15661a642e76f52d09f0b2db63f35/public/AnimationLibrary.glb',
 licenseEvidence:'https://github.com/pmndrs/ecctrl/blob/e2cab804f9f15661a642e76f52d09f0b2db63f35/NOTICE',
 originalFilename:'Quaternius-AnimationLibrary.glb',sha256:hash,bytes:bytes.length,
 extraction:'Original GLB node hierarchy + animation channels, CPU AnimationMixer sampled at 120 Hz. Y-up, metres as authored. Floor and initial planar root normalized. Support is a height-based hypothesis, not measured ground forces.',
 limitations:'Human clips are source-task references only. Walk/jog require rolling robot task adaptation; no claim of robot walking/running. Jump_Start/Jump_Land are isolated human phases, not proof of robot jump or landing capability.'};
const manifest={schema:'quaternius-source-task-manifest/1',provenance,clips:[]};
for(const [id,name,label] of requests){
 const clip=asset.animations.find(c=>c.name===name);if(!clip)throw Error('Missing source clip '+name);
 const root=asset.scene.clone(true),find=name=>root.getObjectByName(T.PropertyBinding.sanitizeNodeName(name));
 const hips=find('DEF-hips'),motionRoot=find('root');
 const legs=['L','R'].map(side=>({hip:find('DEF-thigh.'+side),knee:find('DEF-shin.'+side),foot:find('DEF-foot.'+side)}));
 if(!hips||legs.some(l=>Object.values(l).some(n=>!n)))throw Error('Missing source lower-limb hierarchy');
 const mixer=new T.AnimationMixer(root),action=mixer.clipAction(clip);action.setLoop(T.LoopOnce,1);action.clampWhenFinished=true;action.play();
 const fps=120,count=Math.ceil(clip.duration*fps)+1,frames=[];
 for(let i=0;i<count;i++){
  const time=Math.min(clip.duration,i/fps);mixer.setTime(time);root.updateMatrixWorld(true);
  const lower=legs.map(l=>Object.fromEntries(Object.entries(l).map(([k,n])=>[k,point(n)])));
  frames.push({time:round(time),sourceTime:round(time),root:point(hips),rotation:hips.getWorldQuaternion(new T.Quaternion()).toArray(),
   motionRoot:motionRoot?point(motionRoot):[0,0,0],legs:lower});
 }
 const floor=quantile(frames.flatMap(f=>f.legs.map(l=>l.foot[1])),.03),origin=[...frames[0].root];
 const legLength=quantile(frames.flatMap(f=>f.legs.map(l=>vec(l.hip).distanceTo(vec(l.knee))+vec(l.knee).distanceTo(vec(l.foot)))),.5);
 if(!(legLength>.1&&legLength<5))throw Error('Implausible source unit scale '+legLength);
 for(const frame of frames){
  for(const p of [frame.root,frame.motionRoot,...frame.legs.flatMap(l=>Object.values(l))]){p[0]-=origin[0];p[1]-=floor;p[2]-=origin[2];}
  frame.contact=frame.legs.map(l=>l.foot[1]<legLength*.05);
  frame.kneeFlexion=frame.legs.map(l=>Math.acos(T.MathUtils.clamp(vec(l.knee).sub(vec(l.hip)).normalize().dot(vec(l.foot).sub(vec(l.knee)).normalize()),-1,1)));
 }
 const raw=frames.map(f=>[...f.contact]);for(let i=0;i<frames.length;i++)frames[i].contact=[0,1].map(s=>{let yes=0,total=0;for(let j=Math.max(0,i-2);j<=Math.min(frames.length-1,i+2);j++){yes+=raw[j][s]?1:0;total++;}return yes>=total/2;});
 for(let i=0;i<frames.length;i++){
  const before=frames[Math.max(0,i-1)],after=frames[Math.min(frames.length-1,i+1)],dt=after.time-before.time;
  frames[i].rootVelocity=after.root.map((v,k)=>dt?(v-before.root[k])/dt:0);
  frames[i].ankleVelocity=[0,1].map(s=>after.legs[s].foot.map((v,k)=>dt?(v-before.legs[s].foot[k])/dt:0));
  frames[i].supportIntent=[...frames[i].contact];
 }
 const supportSpans=[];let spanStart=0;
 for(let i=1;i<=frames.length;i++)if(i===frames.length||frames[i].contact.some((x,s)=>x!==frames[spanStart].contact[s])){
  supportSpans.push({start:frames[spanStart].time,end:frames[Math.min(i,frames.length-1)].time,supportIntent:[...frames[spanStart].contact]});spanStart=i;
 }
 const maxMeanFlexion=frames.reduce((best,f)=>f.kneeFlexion[0]+f.kneeFlexion[1]>best.kneeFlexion[0]+best.kneeFlexion[1]?f:best,frames[0]);
 const payload={schema:'human-source-tasks/1',id:'quaternius-'+id,name:label,animationName:name,fps,duration:round(clip.duration),legLength:round(legLength),
  units:{time:'seconds',length:'metres',angles:'radians'},world:'Y-up; normalize initial hip XZ and 3rd-percentile foot floor',format:'glTF 2.0 original animation channels',
  normalization:{sourceFloorY:floor,sourceInitialHip:origin},source:{...provenance,animation:name},
  contactInference:{method:'3rd-percentile ankle-origin floor + 5% leg-length threshold + 5-sample majority',warning:'Ankle origins are not sole contact points; toe/foot orientation and source authoring may bias contact. Re-establish robot wheel-contact tasks, especially for crouch hold and isolated jump clips.'},
  phaseHints:{supportSpans,maxMeanKneeFlexionTime:maxMeanFlexion.time,verifiedRobotPhases:false},
  frames:JSON.parse(JSON.stringify(frames,(_,v)=>typeof v==='number'?round(v):v))};
 const filename=id+'-120hz.json',text=JSON.stringify(payload);fs.writeFileSync(out+filename,text);
 manifest.clips.push({id:payload.id,animation:name,name:label,file:filename,duration:payload.duration,samples:frames.length,legLength:payload.legLength,
  sha256:crypto.createHash('sha256').update(text).digest('hex'),singleSupportFrames:frames.filter(f=>f.contact[0]!==f.contact[1]).length,flightFrames:frames.filter(f=>!f.contact.some(Boolean)).length,
  kneeRange:[0,1].map(s=>[Math.min(...frames.map(f=>f.kneeFlexion[s])),Math.max(...frames.map(f=>f.kneeFlexion[s]))])});
 console.log(id,frames.length,'frames',round(clip.duration,3),'s','legLength',round(legLength,3));
 mixer.stopAllAction();mixer.uncacheRoot(root);
}
fs.writeFileSync(out+'sources.json',JSON.stringify(manifest,null,2));console.log('Wrote source-only task manifest:',out+'sources.json');
