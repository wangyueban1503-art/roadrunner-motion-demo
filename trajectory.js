import * as T from 'three';

export function evaluateCurve(curve,time) {
  const {degree:p,knots,controls}=curve;
  const n=controls.length;
  const u=T.MathUtils.clamp(time/(curve.timeScale||1),knots[p],knots[n]);
  let k=n-1;
  if(u<knots[n]) { k=p; while(k<n-1 && knots[k+1]<=u)k++; }
  const d=Array.from({length:p+1},(_,j)=>[...controls[k-p+j]]);
  for(let r=1;r<=p;r++)for(let j=p;j>=r;j--){
    const low=knots[k-p+j],high=knots[k+j+1-r];
    const alpha=high>low?(u-low)/(high-low):0;
    for(let c=0;c<d[j].length;c++)d[j][c]=(1-alpha)*d[j-1][c]+alpha*d[j][c];
  }
  return d[p];
}

export async function loadCheckedTrajectory(entry,motion,adapter) {
  const response=await fetch('./assets/motions/processed/'+entry.id+'.json?v=20261207-compare4');
  if(!response.ok)throw new Error('离线校验轨迹未准备好，请取消勾选后查看实时试算。');
  const data=await response.json();
  if(!data.passedGeometryChecks)throw new Error('该动作未通过接触/碰撞检查，未作为校验动作播放。可取消勾选查看旧版试算。');
  if(!data.rollingCheckPassed)throw new Error('该动作侧滑仍超出当前筛查阈值，未作为校验动作播放。');
  // The checked clip already contains the solved robot motion. Only align the
  // source display here; do not repeat per-frame inverse kinematics on startup.
  const scale=adapter.legLength/motion.legLength;
  const first=motion.frames[0];
  const initialHeading=new T.Euler().setFromQuaternion(new T.Quaternion().fromArray(first.rotation),'YXZ').y;
  const sourceSide=new T.Vector3().fromArray(first.legs[0].hip)
    .sub(new T.Vector3().fromArray(first.legs[1].hip)).applyAxisAngle(new T.Vector3(0,1,0),-initialHeading).x;
  const lateralSign=Math.sign(sourceSide*(adapter.legs[0].hip.x-adapter.legs[1].hip.x))||1;
  const referenceTravel=motion.frames.reduce((sum,frame,index)=>!index?0:sum+Math.hypot(frame.root[0]-motion.frames[index-1].root[0],frame.root[2]-motion.frames[index-1].root[2])*scale,0);
  const timeScale=data.duration/motion.duration;
  const playbackMotion={...motion,timeScale,duration:data.duration,fps:motion.fps/timeScale,
    frames:motion.frames.map(frame=>({...frame,time:frame.time*timeScale}))};
  const after=data.after;
  return {motion:playbackMotion,frames:data.frames,fps:data.fps,duration:data.duration,curve:data.curve,
    jointOrder:data.jointOrder,validation:data.validation,nativeAudit:data,
    classification:'通过当前模型的接触与碰撞筛查 · 平衡未验证',profileName:adapter.profile.name,
    sourceAlignment:{initialHeading,lateralSign},scale,
    steeringJoints:adapter.legs.map(leg=>leg.yawNode?.name||null),
    joints:adapter.legs.map(leg=>leg.variables.map(v=>v.node.name)),method:data.method,
    metrics:{frames:data.frames.length,clippedFrames:0,unreachableFrames:0,
      singleSupportFrames:data.frames.filter(f=>f.contact[0]!==f.contact[1]).length,flightFrames:0,
      maxError:after.supportGapMaxM,supportOffsetMax:0,rollingMismatchFrames:0,
      meanLateralSpeed:after.meanLateralSpeedMps,contactLimitedFrames:0,
      robotTravel:data.frames.reduce((sum,f,i)=>!i?0:sum+Math.hypot(f.position[0]-data.frames[i-1].position[0],f.position[2]-data.frames[i-1].position[2]),0),
      referenceTravel,supportHeightErrorMax:after.supportGapMaxM},inferred:false};
}

export async function loadExperimentalTrajectory(entry,motion,adapter,variant=false){
  const mode=typeof variant==='string'?variant:variant?'physics':'reference';
  const physics=mode==='physics',kinematic=mode==='kinematic';
  const response=await fetch((kinematic?entry.kinematicUrl:physics?entry.physicsUrl:entry.referenceUrl)+'?v=20261207-compare4');
  if(!response.ok)throw new Error('该动作的仿真文件暂时无法读取。');
  const data=await response.json();
  const first=motion.frames[0],scale=adapter.legLength/motion.legLength;
  const heading=new T.Euler().setFromQuaternion(new T.Quaternion().fromArray(first.rotation),'YXZ').y;
  const side=new T.Vector3().fromArray(first.legs[0].hip).sub(new T.Vector3().fromArray(first.legs[1].hip)).applyAxisAngle(new T.Vector3(0,1,0),-heading).x;
  return {motion,frames:data.frames,fps:data.fps,duration:data.duration,jointOrder:data.jointOrder,curve:data.curve,
    physicsReport:data.physicsReport,referenceReport:data.referenceReport,sourceTimes:true,kinematicComparison:data.kinematicComparison,variant:mode,
    classification:kinematic?'A · 本次无物理拟合测试':physics?(data.physicsReport.shortHorizonTrackingPassed?'B · 原物理回放：短时跟踪通过':'B · 原物理回放：测试未通过'):'保留上轮拟合目标 · 不代表物理执行',
    sourceAlignment:{initialHeading:heading,lateralSign:Math.sign(side*(adapter.legs[0].hip.x-adapter.legs[1].hip.x))||1},scale,
    joints:adapter.legs.map(leg=>leg.variables.map(v=>v.node.name)),validation:data.validation,
    metrics:{frames:data.frames.length,clippedFrames:0,unreachableFrames:0,singleSupportFrames:data.frames.filter(f=>f.contact[0]!==f.contact[1]).length,flightFrames:data.frames.filter(f=>!f.contact[0]&&!f.contact[1]).length},
    method:physics?'recorded-MuJoCo-torque-driven-states':'robot-specific-contact-and-COM-task-fitting'};
}
