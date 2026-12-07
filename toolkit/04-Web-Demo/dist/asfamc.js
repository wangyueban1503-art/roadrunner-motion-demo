import * as T from 'three';

// VICON/Acclaim fixed-axis rotations: C * R * C^-1; offsets are in the ASF reference frame.
// Specification: https://graphics.cs.cmu.edu/nsp/course/cs229/info/ACCLAIMdef.html
export function acclaimToBVH(asfText, amcText, fps = 120) {
  if (!Number.isFinite(fps) || fps < 1 || fps > 240) throw new Error('请填写 1–240 Hz 的 AMC 采样率。');
  if (asfText.length > 1000000 || amcText.length > 24000000) throw new Error('Acclaim 文件过大。');
  const lines = asfText.split(/\r?\n/).map(line => line.trim());
  const bones = new Map();
  let section = '', bone = null, lengthUnit = 1;
  const root = {name:'root', direction:[0,0,0], length:0, axis:[0,0,0], dof:[], children:[]};
  bones.set('root',root);
  for (const line of lines) {
    if (!line || line.startsWith('#')) continue;
    if (line.startsWith(':')) {section = line.split(/\s+/)[0];continue;}
    const [key,...values] = line.split(/\s+/);
    if (section === ':units' && key === 'angle' && values[0] !== 'deg') throw new Error('当前只支持角度为 deg 的 ASF。');
    if (section === ':root' && key === 'axis' && values[0] !== 'XYZ') throw new Error('当前只支持 XYZ 根轴。');
    if (section === ':units' && key === 'length') lengthUnit = Number(values[0]);
    if (section === ':root') {
      if (key === 'order') root.order = values.map(v=>v.toLowerCase());
      if (key === 'orientation') root.axis = values.map(Number);
      if (key === 'position' && values.some(v=>Number(v)!==0)) throw new Error('当前只支持零初始根位置的 ASF。');
    }
    if (section === ':bonedata') {
      if (key === 'begin') bone = {direction:[0,0,0],length:0,axis:[0,0,0],dof:[],children:[]};
      else if (key === 'end') {bones.set(bone.name,bone);bone=null;}
      else if (bone) {
        if (key === 'name') bone.name=values[0];
        if (key === 'direction') bone.direction=values.map(Number);
        if (key === 'length') bone.length=Number(values[0]);
        if (key === 'dof') bone.dof=values;
        if (key === 'axis') {
          if (values[3] !== 'XYZ') throw new Error('当前 ASF 解析器只支持 XYZ 固定轴。');
          bone.axis=values.slice(0,3).map(Number);
        }
      }
    }
    if (section === ':hierarchy' && bones.has(key)) {
      for (const name of values) {
        if (!bones.has(name)) throw new Error('ASF 层级引用未知关节。');
        const child=bones.get(name);child.parent=bones.get(key);child.parent.children.push(child);
      }
    }
  }
  if (!(lengthUnit>0) || !root.order || bones.size<7) throw new Error('ASF 骨架不完整。');
  // ASF length unit is the number of data units per inch.
  const unit = .0254/lengthUnit;
  const quaternion = angles => new T.Quaternion().setFromEuler(new T.Euler(...angles.map(T.MathUtils.degToRad),'ZYX'));
  for (const bone of bones.values()) {bone.c=quaternion(bone.axis);bone.ci=bone.c.clone().invert();}
  const ordered=[], header=['HIERARCHY'];
  const number = value => Math.abs(value)<1e-10 ? '0' : value.toFixed(8);
  const visit=(bone,depth)=>{
    const pad='  '.repeat(depth), offset=bone.parent ? bone.parent.direction.map(v=>v*bone.parent.length*unit):[0,0,0];
    header.push(pad+(bone===root?'ROOT ':'JOINT ')+bone.name,pad+'{',pad+'  OFFSET '+offset.map(number).join(' '));
    header.push(pad+'  CHANNELS '+(bone===root?'6 Xposition Yposition Zposition ':'3 ')+'Zrotation Yrotation Xrotation');
    ordered.push(bone);
    for(const child of bone.children) visit(child,depth+1);
    if(!bone.children.length) header.push(pad+'  End Site',pad+'  {',pad+'    OFFSET '+bone.direction.map(v=>number(v*bone.length*unit)).join(' '),pad+'  }');
    header.push(pad+'}');
  };
  visit(root,0);
  const frames=[];let frame=null;
  for(const raw of amcText.split(/\r?\n/)) {
    const line=raw.trim();if(!line||line.startsWith('#')||line.startsWith(':'))continue;
    if(/^\d+$/.test(line)){frame={};frames.push(frame);continue;}
    if(!frame)continue;
    const [name,...values]=line.split(/\s+/);frame[name]=values.map(Number);
  }
  if(frames.length<2 || frames.length/fps>180)throw new Error('请选择 0–180 秒的 AMC。');
  const body=[];
  for(const frame of frames){
    const output=[];
    for(const bone of ordered){
      const channels=bone===root?root.order:bone.dof, values=frame[bone.name]||[];
      if(channels.length && values.length!==channels.length)throw new Error('AMC 通道数不匹配：'+bone.name);
      const map=Object.fromEntries(channels.map((c,i)=>[c,values[i]]));
      if(bone===root)output.push(...['tx','ty','tz'].map(c=>number((map[c]||0)*unit)));
      const rotation=quaternion(['rx','ry','rz'].map(c=>map[c]||0));
      const local=bone.c.clone().multiply(rotation).multiply(bone.ci);
      const e=new T.Euler().setFromQuaternion(local,'ZYX');
      output.push(...[e.z,e.y,e.x].map(value=>number(T.MathUtils.radToDeg(value))));
    }
    body.push(output.join(' '));
  }
  return header.join('\n')+'\nMOTION\nFrames: '+frames.length+'\nFrame Time: '+number(1/fps)+'\n'+body.join('\n')+'\n';
}
