// Visual adapter only. World root has exactly one owner: RobotController.
import * as T from 'three';
export function createPoseAdapter(model){
 for(const side of ['L','R']){
  const roll=model.getObjectByName(side+'_Hip_roll');if(!roll)throw Error('Robot hip hierarchy missing');
  if(!model.getObjectByName(side+'_Hip_yaw_demo')){const yaw=new T.Group();yaw.name=side+'_Hip_yaw_demo';yaw.position.copy(roll.position);roll.parent.add(yaw);yaw.add(roll);roll.position.set(0,0,0);}
  model.getObjectByName(side+'_Hip_pitch').rotation.x=0;model.getObjectByName(side+'_Knee_pitch').rotation.x=0;
 }
 const defs=[];for(const [side,start] of [['L',6],['R',11]])for(const [i,name,axis] of [[0,'Hip_yaw_demo',[0,1,0]],[1,'Hip_roll',[0,0,1]],[2,'Hip_pitch',[1,0,0]],[3,'Knee_pitch',[1,0,0]],[4,'Wheel_spin',[1,0,0]]]){const node=model.getObjectByName(side+'_'+name);if(!node)throw Error('Robot joint missing: '+name);defs.push({index:start+i,node,rest:node.quaternion.clone(),axis:new T.Vector3(...axis)});}
 const root=new T.Group();root.add(model);const rot=new T.Quaternion(),x=new T.Vector3(1,0,0),y=new T.Vector3(0,1,0),z=new T.Vector3(0,0,1);
 return {root,apply(q){root.position.set(q[0],q[2],-q[1]);root.quaternion.setFromAxisAngle(y,q[3]).multiply(rot.setFromAxisAngle(x,q[4])).multiply(new T.Quaternion().setFromAxisAngle(z,q[5]));for(const d of defs)d.node.quaternion.copy(d.rest).multiply(rot.setFromAxisAngle(d.axis,q[d.index]));root.updateMatrixWorld(true);},wheelNodes:['L','R'].map(s=>model.getObjectByName(s+'_Wheel_spin'))};
}
