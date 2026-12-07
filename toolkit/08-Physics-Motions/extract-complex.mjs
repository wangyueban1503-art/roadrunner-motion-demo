import fs from 'node:fs';
import {pathToFileURL,fileURLToPath} from 'node:url';
const lab=fileURLToPath(new URL('../',import.meta.url)).replaceAll('\\','/');
const base=lab+'04-Web-Demo/dist/',out=lab+'08-Physics-Motions/';
const three=pathToFileURL(base+'vendor/three.module.min.js').href;
const data=s=>'data:text/javascript;base64,'+Buffer.from(s).toString('base64');
const rewrite=p=>fs.readFileSync(base+p,'utf8').replaceAll("'three'",JSON.stringify(three));
const bvh=data(rewrite('vendor/addons/loaders/BVHLoader.js'));
const curve=data(rewrite('trajectory.js'));
const retarget=data(rewrite('retarget.js').replace("'three/addons/loaders/BVHLoader.js'",JSON.stringify(bvh)).replace(/'\.\/trajectory\.js\?v=[^']+'/g,JSON.stringify(curve)));
const {decodeBVH}=await import(retarget);
const {acclaimToBVH}=await import(data(rewrite('asfamc.js')));
const asf=fs.readFileSync(base+'assets/motions/hdm05/HDM_dg.asf','utf8');
const amc=fs.readFileSync(out+'sources/HDM_dg_07-01_06_120.amc','utf8');
const converted=acclaimToBVH(asf,amc,120);
fs.writeFileSync(out+'sources/HDM_dg_07-01_06_120.bvh',converted);
for(const [id,text] of [['jump',converted],['skating',fs.readFileSync(base+'assets/motions/hdm05/HDM_dg_07-01_01_120.bvh','utf8')]]){
 const motion=decodeBVH(text,id);
 fs.writeFileSync(out+'sources/'+id+'-features.json',JSON.stringify(motion));
 console.log(id,'duration',motion.duration,'leg',motion.legLength,'rootY',Math.min(...motion.frames.map(f=>f.root[1])),Math.max(...motion.frames.map(f=>f.root[1])));
 const spans=[];let last='';for(const f of motion.frames){const key=f.contact.map(Number).join('');if(key!==last){spans.push([f.time,key]);last=key;}}
 console.log('support spans',JSON.stringify(spans));
 console.log('lowest',motion.frames.reduce((a,b)=>a.root[1]<b.root[1]?a:b).time);
}
