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
  const response=await fetch('./assets/motions/processed/'+entry.id+'.json?v=20261207-fit1');
  if(!response.ok)throw new Error('离线校验轨迹未准备好，请取消勾选后查看实时试算。');
  const data=await response.json();
  if(!data.passedGeometryChecks)throw new Error('该动作未通过接触/碰撞检查，未作为校验动作播放。可取消勾选查看旧版试算。');
  if(!data.rollingCheckPassed)throw new Error('该动作侧滑仍超出当前筛查阈值，未作为校验动作播放。');
  const old=adapter.compile(motion,{rollingConstraint:false});
  const timeScale=data.duration/motion.duration;
  const playbackMotion={...motion,timeScale,duration:data.duration,fps:motion.fps/timeScale,
    frames:motion.frames.map(frame=>({...frame,time:frame.time*timeScale}))};
  const after=data.after;
  return {motion:playbackMotion,frames:data.frames,fps:data.fps,duration:data.duration,curve:data.curve,
    jointOrder:data.jointOrder,validation:data.validation,nativeAudit:data,
    classification:'通过当前模型的接触与碰撞筛查 · 平衡未验证',profileName:adapter.profile.name,
    sourceAlignment:old.sourceAlignment,scale:adapter.legLength/motion.legLength,
    steeringJoints:adapter.legs.map(leg=>leg.yawNode?.name||null),
    joints:adapter.legs.map(leg=>leg.variables.map(v=>v.node.name)),method:data.method,
    metrics:{frames:data.frames.length,clippedFrames:0,unreachableFrames:0,
      singleSupportFrames:data.frames.filter(f=>f.contact[0]!==f.contact[1]).length,flightFrames:0,
      maxError:after.supportGapMaxM,supportOffsetMax:0,rollingMismatchFrames:0,
      meanLateralSpeed:after.meanLateralSpeedMps,contactLimitedFrames:0,
      robotTravel:data.frames.reduce((sum,f,i)=>!i?0:sum+Math.hypot(f.position[0]-data.frames[i-1].position[0],f.position[2]-data.frames[i-1].position[2]),0),
      referenceTravel:old.metrics.referenceTravel,supportHeightErrorMax:after.supportGapMaxM},inferred:false};
}
