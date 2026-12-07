import fs from 'node:fs';
import {fileURLToPath,pathToFileURL} from 'node:url';
const lab=fileURLToPath(new URL('../',import.meta.url)).replaceAll('\\','/');
const web=lab+'04-Web-Demo/dist/',out=lab+'11-Kinematic-Compare/inputs/';fs.mkdirSync(out,{recursive:true});
const three=pathToFileURL(web+'vendor/three.module.min.js').href;
const data=s=>'data:text/javascript;base64,'+Buffer.from(s).toString('base64');
const rewrite=file=>fs.readFileSync(web+file,'utf8').replaceAll("'three'",JSON.stringify(three));
const bvh=data(rewrite('vendor/addons/loaders/BVHLoader.js')),curve=data(rewrite('trajectory.js'));
const module=data(rewrite('retarget.js').replace('const fps = 30;','const fps = 120;').replace("'three/addons/loaders/BVHLoader.js'",JSON.stringify(bvh)).replace(/'\.\/trajectory\.js\?v=[^']+'/g,JSON.stringify(curve)));
const {decodeBVH}=await import(module);
for(const [name,path] of [['jump','assets/motions/complex/HDM_dg_07-01_06_120.bvh'],['skating','assets/motions/hdm05/HDM_dg_07-01_01_120.bvh']]){
 const motion=decodeBVH(fs.readFileSync(web+path,'utf8'),name,{fps:120});
 motion.frames=motion.frames.map(({skeleton,...frame})=>frame);
 fs.writeFileSync(out+name+'-120hz.json',JSON.stringify(motion));console.log(name,motion.frames.length,motion.fps);
}
